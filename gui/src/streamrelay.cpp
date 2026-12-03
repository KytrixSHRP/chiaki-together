// SPDX-License-Identifier: LicenseRef-AGPL-3.0-only-OpenSSL

#include "streamrelay.h"

#include <chiaki/sock.h>
#include <chiaki/time.h>

#ifdef _WIN32
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/mathematics.h>
}

#include <chrono>
#include <cstdlib>
#include <cstring>

namespace
{

constexpr int64_t US = 1000000;
// While the player's stream lost frames this recently, hold back keyframe requests
constexpr int64_t HOST_LOSS_IDR_HOLD_US = 10 * US;
// This many loss events within the window pause the relay
constexpr int64_t HOST_LOSS_WINDOW_US = 10 * US;
constexpr size_t HOST_LOSS_PAUSE_EVENTS = 3;
constexpr int64_t HOST_LOSS_PAUSE_US = 15 * US;
constexpr int64_t RECONNECT_DELAY_US = 2 * US;
constexpr int64_t STATS_INTERVAL_US = 60 * US;
constexpr int MIN_IDR_COOLDOWN_S = 2;

int64_t NowUs()
{
	return (int64_t)chiaki_time_now_monotonic_us();
}

int EnvInt(const char *name, int def)
{
	const char *v = std::getenv(name);
	if(!v || !*v)
		return def;
	return std::atoi(v);
}

/**
 * Calls fn(nal_type) for each NAL unit in an Annex-B buffer.
 * Stops early when fn returns false.
 */
template<typename Fn> void ForEachNal(const uint8_t *buf, size_t size, bool hevc, Fn fn)
{
	size_t i = 0;
	while(i + 3 < size)
	{
		if(buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1)
		{
			size_t hdr = i + 3;
			if(hdr >= size)
				return;
			int type = hevc ? ((buf[hdr] >> 1) & 0x3f) : (buf[hdr] & 0x1f);
			if(!fn(type))
				return;
			i = hdr + 1;
		}
		else
			i++;
	}
}

bool IsParamSet(int type, bool hevc)
{
	return hevc ? (type >= 32 && type <= 34) : (type == 7 || type == 8);
}

bool IsSlice(int type, bool hevc)
{
	return hevc ? (type <= 31) : (type >= 1 && type <= 5);
}

bool ContainsParamSets(const uint8_t *buf, size_t size, bool hevc)
{
	bool found = false;
	ForEachNal(buf, size, hevc, [&](int type) {
		if(IsParamSet(type, hevc))
			found = true;
		return !found;
	});
	return found;
}

int InterruptCb(void *opaque)
{
	return static_cast<std::atomic<bool> *>(opaque)->load() ? 1 : 0;
}

std::string AvErr(int err)
{
	char buf[AV_ERROR_MAX_STRING_SIZE] = { 0 };
	av_strerror(err, buf, sizeof(buf));
	return buf;
}

} // namespace

bool StreamRelayIsKeyframe(const uint8_t *buf, size_t size, bool hevc)
{
	bool key = false;
	ForEachNal(buf, size, hevc, [&](int type) {
		if(!IsSlice(type, hevc))
			return true; // parameter sets, SEI, AUD: keep looking
		// The first slice decides; all slices of a PS5 frame share its type.
		// H.264: IDR = 5. HEVC: IRAP pictures are 16..23 (BLA, IDR, CRA).
		key = hevc ? (type >= 16 && type <= 23) : (type == 5);
		return false;
	});
	return key;
}

bool StreamRelayIsParamSetsOnly(const uint8_t *buf, size_t size, bool hevc)
{
	bool param_sets = false;
	bool slice = false;
	ForEachNal(buf, size, hevc, [&](int type) {
		if(IsParamSet(type, hevc))
			param_sets = true;
		else if(IsSlice(type, hevc))
			slice = true;
		return !slice;
	});
	return param_sets && !slice;
}

std::string StreamRelayRedactUrl(const std::string &url)
{
	std::string out = url;
	// passphrase=VALUE -> passphrase=***
	size_t key = out.find("passphrase=");
	if(key != std::string::npos)
	{
		size_t start = key + strlen("passphrase=");
		size_t end = out.find('&', start);
		out.replace(start, (end == std::string::npos ? out.size() : end) - start, "***");
	}
	// streamid=action:path:user:password -> streamid=action:path:user:***
	key = out.find("streamid=");
	if(key != std::string::npos)
	{
		size_t start = key + strlen("streamid=");
		size_t end = out.find('&', start);
		if(end == std::string::npos)
			end = out.size();
		size_t colon = start;
		for(int i = 0; i < 3 && colon != std::string::npos; i++)
		{
			colon = out.find(':', colon);
			if(colon != std::string::npos && colon < end)
				colon++;
			else
				colon = std::string::npos;
		}
		if(colon != std::string::npos)
			out.replace(colon, end - colon, "***");
	}
	return out;
}

namespace
{

/** The tuning knobs, from the environment, for both the settings and CHIAKI_RELAY_URL */
void TuningFromEnv(StreamRelay::Config *config)
{
	config->idr_cooldown_s = EnvInt("CHIAKI_RELAY_IDR_COOLDOWN_S", 5);
	if(config->idr_cooldown_s < MIN_IDR_COOLDOWN_S)
		config->idr_cooldown_s = MIN_IDR_COOLDOWN_S;
	config->idr_interval_s = EnvInt("CHIAKI_RELAY_IDR_INTERVAL_S", 0);
	if(config->idr_interval_s > 0 && config->idr_interval_s < config->idr_cooldown_s)
		config->idr_interval_s = config->idr_cooldown_s;
	config->idr_port = EnvInt("CHIAKI_RELAY_IDR_PORT", 9998);
	int queue = EnvInt("CHIAKI_RELAY_QUEUE", 120);
	config->queue_frames = queue < 10 ? 10 : (size_t)queue;
	config->maxbw_mbps = EnvInt("CHIAKI_RELAY_MAXBW_MBPS", 0);
	config->audio_offset_ms = EnvInt("CHIAKI_RELAY_AUDIO_OFFSET_MS", 30);
}

std::string Trim(const std::string &s)
{
	size_t start = s.find_first_not_of(" \t\r\n");
	if(start == std::string::npos)
		return "";
	size_t end = s.find_last_not_of(" \t\r\n");
	return s.substr(start, end - start + 1);
}

} // namespace

bool StreamRelay::ConfigFromEnv(Config *config)
{
	const char *url = std::getenv("CHIAKI_RELAY_URL");
	config->url = url ? url : "";
	config->streamid.clear();
	config->passphrase.clear();
	config->log_destination = StreamRelayRedactUrl(config->url);
	config->stats_only = EnvInt("CHIAKI_RELAY_STATS", 0) != 0 && config->url.empty();
	TuningFromEnv(config);
	config->audio = EnvInt("CHIAKI_RELAY_AUDIO", 1) != 0;
	return !config->url.empty() || config->stats_only;
}

bool StreamRelay::ConfigFromUserSettings(const UserSettings &settings, Config *config, std::string *error)
{
	auto fail = [error](const std::string &reason) {
		if(error)
			*error = reason;
		return false;
	};

	std::string server = Trim(settings.server);
	if(server.rfind("srt://", 0) == 0)
		server = server.substr(strlen("srt://"));
	while(!server.empty() && server.back() == '/')
		server.pop_back();
	if(server.empty())
		return fail("the server is empty");
	if(server.find_first_of("/?#&@ ") != std::string::npos)
		return fail("the server must look like 127.0.0.1:8890");
	if(server.find(':') == std::string::npos)
		server += ":8890";

	std::string path = Trim(settings.path);
	while(!path.empty() && path.front() == '/')
		path.erase(path.begin());
	if(path.empty())
		return fail("the path is empty");
	// MediaMTX splits the SRT stream id on ':' (publish:path:user:password)
	if(path.find(':') != std::string::npos)
		return fail("the path cannot contain ':'");
	std::string user = Trim(settings.user);
	if(user.find(':') != std::string::npos)
		return fail("the user cannot contain ':'");
	if(settings.password.find(':') != std::string::npos)
		return fail("the password cannot contain ':'");

	// SRT only accepts passphrases of 10 to 79 characters; anything else fails before connecting
	size_t passphrase_len = settings.passphrase.size();
	if(passphrase_len && (passphrase_len < 10 || passphrase_len > 79))
		return fail("the passphrase must have 10 to 79 characters (it has " + std::to_string(passphrase_len) + ")");

	config->url = "srt://" + server;
	config->streamid = "publish:" + path;
	if(!user.empty() || !settings.password.empty())
		config->streamid += ":" + user + ":" + settings.password;
	config->passphrase = settings.passphrase;
	config->log_destination = config->url + " (path " + path + (user.empty() ? "" : ", user " + user)
		+ (config->passphrase.empty() ? ", no passphrase" : "") + ")";
	config->stats_only = false;
	TuningFromEnv(config);
	config->audio = settings.audio;
	return true;
}

StreamRelay::StreamRelay(const Config &config, ChiakiCodec codec, unsigned int fps, ChiakiLog *log,
		std::function<void()> request_idr, std::function<void(Status)> on_status)
	: config(config), codec(codec), fps(fps ? fps : 60), log(log), request_idr(std::move(request_idr)),
	on_status(std::move(on_status))
{
	if(this->config.stats_only)
		CHIAKI_LOGI(log, "Relay: stats only, counting keyframes, nothing is sent");
	else
		CHIAKI_LOGI(log, "Relay: on, destination %s, %s, keyframe cooldown %d s, periodic keyframe %d s, request port %d",
				this->config.log_destination.c_str(), this->config.audio ? "video + audio" : "video only",
				this->config.idr_cooldown_s, this->config.idr_interval_s, this->config.idr_port);
	worker = std::thread(&StreamRelay::WorkerLoop, this);
}

StreamRelay::~StreamRelay()
{
	Stop();
}

void StreamRelay::Stop()
{
	{
		std::deque<Frame> trash;
		std::lock_guard<std::mutex> lock(mutex);
		if(stop && !worker.joinable())
			return;
		stop = true;
		trash.swap(queue);
	}
	interrupt = true;
	cond.notify_all();
	if(worker.joinable())
		worker.join();
}

void StreamRelay::Push(const uint8_t *buf, size_t buf_size, int32_t frames_lost)
{
	if(!buf || !buf_size)
		return;
	// Push() runs on the network thread while video flows, so the stream connection is up.
	// That makes this the one safe place to send the keyframe request the worker asked for.
	if(idr_request_due.exchange(false) && request_idr)
		request_idr();
	int64_t now = NowUs();
	bool hevc = chiaki_codec_is_h265(codec);

	if(StreamRelayIsParamSetsOnly(buf, buf_size, hevc))
	{
		std::vector<uint8_t> ps(buf, buf + buf_size);
		std::lock_guard<std::mutex> lock(mutex);
		param_sets.swap(ps);
		return;
	}

	bool key = StreamRelayIsKeyframe(buf, buf_size, hevc);
	bool sending = !config.stats_only && output_ready.load(std::memory_order_relaxed);
	// Copy outside the lock so the lock is only held for O(1) queue work
	Frame frame;
	if(sending)
	{
		frame.data.assign(buf, buf + buf_size);
		frame.time_us = now;
		frame.keyframe = key;
	}

	std::deque<Frame> trash; // declared before the lock: destroyed after it is released
	std::lock_guard<std::mutex> lock(mutex);
	stat_frames++;
	if(key)
		stat_keyframes++;

	if(frames_lost > 0)
	{
		host_loss_last_us = now;
		host_loss_events.push_back(now);
		while(!host_loss_events.empty() && now - host_loss_events.front() > HOST_LOSS_WINDOW_US)
			host_loss_events.pop_front();
		if(!config.stats_only && host_loss_events.size() >= HOST_LOSS_PAUSE_EVENTS && now >= paused_until_us)
		{
			paused_until_us = now + HOST_LOSS_PAUSE_US;
			pause_started = true;
			stat_dropped += queue.size();
			trash.swap(queue); // freed after unlocking
			resync = true;
		}
	}

	if(stop || !sending)
		return;

	if(now < paused_until_us)
	{
		stat_dropped++;
		return;
	}

	if(resync)
	{
		if(!key)
		{
			stat_dropped++;
			want_idr = true;
			return;
		}
		resync = false;
	}

	if(queue.size() >= config.queue_frames)
	{
		// The output fell behind: start over from the next keyframe instead of waiting
		stat_dropped += queue.size();
		trash.swap(queue); // freed after unlocking
		want_idr = true;
		if(!key)
		{
			resync = true;
			stat_dropped++;
			return;
		}
	}

	queue.push_back(std::move(frame));
	cond.notify_one();
}

void StreamRelay::SetAudioHeader(unsigned int channels, unsigned int rate, unsigned int frame_size)
{
	if(channels)
		audio_channels = channels;
	if(rate)
		audio_rate = rate;
	if(frame_size)
		audio_frame_size = frame_size;
	if(config.audio && !config.stats_only && (channels != 2 || rate != 48000))
		CHIAKI_LOGW(log, "Relay: PS5 audio is %u ch / %u Hz; spectators' stream is set up for 2 ch / 48000 Hz",
				channels, rate);
}

void StreamRelay::PushAudio(const uint8_t *buf, size_t buf_size)
{
	// A NULL buffer is a lost packet (the player's decoder conceals it); spectators just skip it,
	// and the next packet's timestamp is re-anchored to the clock if the gap grew too large.
	if(!config.audio || config.stats_only || !buf || !buf_size)
		return;
	if(!output_ready.load(std::memory_order_relaxed))
		return;
	Frame frame;
	frame.data.assign(buf, buf + buf_size);
	frame.time_us = NowUs();
	frame.audio = true;

	std::deque<Frame> trash; // declared before the lock: destroyed after it is released
	std::lock_guard<std::mutex> lock(mutex);
	// Audio waits for video: nothing goes out until the stream restarts on a keyframe
	if(stop || resync || frame.time_us < paused_until_us)
		return;
	// Audio is tiny; only cap it so a stalled output cannot grow the queue without bound
	if(queue.size() >= config.queue_frames * 3)
		return;
	queue.push_back(std::move(frame));
	cond.notify_one();
}

void StreamRelay::WorkerLoop()
{
	OpenIdrSocket();
	stats_last_us = NowUs();
	bool pending_idr = false;
	// Before the first (possibly slow) connection attempt, so the stats show it right away
	ReportStatus(config.stats_only ? Status::StatsOnly : Status::Connecting);

	while(true)
	{
		Frame frame;
		bool have_frame = false;
		std::vector<uint8_t> ps;
		int64_t host_loss_last = 0;
		int64_t paused_until = 0;
		bool paused_now = false;
		{
			std::unique_lock<std::mutex> lock(mutex);
			cond.wait_for(lock, std::chrono::milliseconds(100), [this] { return stop || !queue.empty(); });
			if(stop)
				break;
			if(!queue.empty())
			{
				frame = std::move(queue.front());
				queue.pop_front();
				have_frame = true;
				if(frame.keyframe && !frame.audio)
					ps = param_sets;
			}
			if(want_idr)
				pending_idr = true;
			want_idr = false;
			host_loss_last = host_loss_last_us;
			paused_now = pause_started;
			pause_started = false;
			paused_until = paused_until_us;
		}

		int64_t now = NowUs();
		if(paused_now)
			CHIAKI_LOGW(log, "Relay: your stream is losing frames, pausing spectators for %d s",
					(int)(HOST_LOSS_PAUSE_US / US));

		LogStats(now);
		if(config.stats_only)
		{
			ReportStatus(Status::StatsOnly);
			continue;
		}

		if(PollIdrSocket())
			pending_idr = true;

		if(!fmt && now >= reconnect_at_us)
		{
			if(OpenOutput())
			{
				std::deque<Frame> trash;
				std::lock_guard<std::mutex> lock(mutex);
				trash.swap(queue); // freed after unlocking
				resync = true;
				pending_idr = true;
				have_frame = false;
				output_ready = true;
			}
			else
			{
				connect_failed = true;
				reconnect_at_us = now + RECONNECT_DELAY_US;
			}
		}

		if(fmt && header_written && config.idr_interval_s > 0
				&& now - idr_periodic_last_us >= (int64_t)config.idr_interval_s * US)
		{
			pending_idr = true;
			idr_periodic_last_us = now;
		}

		if(pending_idr && fmt)
			pending_idr = !MaybeRequestIdr(now, host_loss_last);

		if(have_frame && fmt)
		{
			if(!frame.audio && frame.keyframe && !ps.empty()
					&& !ContainsParamSets(frame.data.data(), frame.data.size(), chiaki_codec_is_h265(codec)))
				frame.data.insert(frame.data.begin(), ps.begin(), ps.end());
			if(!(frame.audio ? WriteAudio(frame) : WriteFrame(frame)))
			{
				connect_failed = true;
				CloseOutput();
				output_ready = false;
				reconnect_at_us = now + RECONNECT_DELAY_US;
				std::deque<Frame> trash;
				std::lock_guard<std::mutex> lock(mutex);
				trash.swap(queue); // freed after unlocking
				resync = true;
			}
		}

		if(!fmt)
			ReportStatus(connect_failed ? Status::Reconnecting : Status::Connecting);
		else if(now < paused_until)
			ReportStatus(Status::Paused);
		else
			ReportStatus(Status::Connected);
	}

	output_ready = false;
	CloseOutput();
	CloseIdrSocket();
}

void StreamRelay::ReportStatus(Status status)
{
	if(status_reported && status == last_status)
		return;
	status_reported = true;
	last_status = status;
	if(on_status)
		on_status(status);
}

bool StreamRelay::MaybeRequestIdr(int64_t now, int64_t host_loss_last)
{
	if(idr_last_us && now - idr_last_us < (int64_t)config.idr_cooldown_s * US)
		return false;
	if(host_loss_last && now - host_loss_last < HOST_LOSS_IDR_HOLD_US)
		return false;
	idr_last_us = now;
	idr_periodic_last_us = now;
	CHIAKI_LOGI(log, "Relay: requesting a keyframe for spectators");
	idr_request_due = true; // sent by Push() on the network thread
	return true;
}

bool StreamRelay::OpenOutput()
{
	interrupt = false;
	int err = avformat_alloc_output_context2(&fmt, nullptr, "mpegts", config.url.c_str());
	if(err < 0 || !fmt)
	{
		CHIAKI_LOGE(log, "Relay: cannot create MPEG-TS output: %s", AvErr(err).c_str());
		fmt = nullptr;
		return false;
	}
	fmt->interrupt_callback.callback = InterruptCb;
	fmt->interrupt_callback.opaque = &interrupt;
	fmt->flush_packets = 1;
	fmt->max_delay = 0;

	video_stream = avformat_new_stream(fmt, nullptr);
	if(!video_stream)
	{
		CloseOutput();
		return false;
	}
	video_stream->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
	video_stream->codecpar->codec_id = chiaki_codec_is_h265(codec) ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
	video_stream->time_base = AVRational{ 1, 90000 };
	video_stream->avg_frame_rate = AVRational{ (int)fps, 1 };

	if(config.audio)
	{
		// The PS5's Opus packets go out as they are. Declared as 2 ch / 48 kHz, the PS5 default.
		audio_stream = avformat_new_stream(fmt, nullptr);
		if(!audio_stream)
		{
			CloseOutput();
			return false;
		}
		AVCodecParameters *par = audio_stream->codecpar;
		par->codec_type = AVMEDIA_TYPE_AUDIO;
		par->codec_id = AV_CODEC_ID_OPUS;
		par->sample_rate = 48000;
		av_channel_layout_default(&par->ch_layout, 2);
		// OpusHead (RFC 7845): version 1, 2 channels, no pre-skip (the stream is already running),
		// 48 kHz, 0 dB gain, mapping family 0
		static const uint8_t opus_head[19] = {
			'O', 'p', 'u', 's', 'H', 'e', 'a', 'd', 1, 2, 0, 0, 0x80, 0xbb, 0, 0, 0, 0, 0 };
		par->extradata = (uint8_t *)av_mallocz(sizeof(opus_head) + AV_INPUT_BUFFER_PADDING_SIZE);
		if(par->extradata)
		{
			memcpy(par->extradata, opus_head, sizeof(opus_head));
			par->extradata_size = sizeof(opus_head);
		}
		audio_stream->time_base = AVRational{ 1, 90000 };
	}

	AVDictionary *opts = nullptr;
	bool is_srt = config.url.rfind("srt://", 0) == 0;
	if(is_srt && !config.streamid.empty())
	{
		// From the settings: options go to libsrt directly instead of through the URL
		av_dict_set(&opts, "streamid", config.streamid.c_str(), 0);
		av_dict_set_int(&opts, "pkt_size", 1316, 0);
	}
	if(is_srt && !config.passphrase.empty())
		av_dict_set(&opts, "passphrase", config.passphrase.c_str(), 0);
	if(is_srt && config.maxbw_mbps > 0 && config.url.find("maxbw=") == std::string::npos)
	{
		// libsrt takes bytes per second
		int64_t bytes_per_s = (int64_t)config.maxbw_mbps * 1000000 / 8;
		av_dict_set_int(&opts, "maxbw", bytes_per_s, 0);
	}
	err = avio_open2(&fmt->pb, config.url.c_str(), AVIO_FLAG_WRITE, &fmt->interrupt_callback, &opts);
	av_dict_free(&opts);
	if(err < 0)
	{
		CHIAKI_LOGW(log, "Relay: cannot connect to %s: %s (retrying in %d s)",
				config.log_destination.c_str(), AvErr(err).c_str(), (int)(RECONNECT_DELAY_US / US));
		CloseOutput();
		return false;
	}
	header_written = false;
	first_frame_us = -1;
	last_pts = -1;
	audio_next_pts = -1;
	audio_last_pts = -1;
	CHIAKI_LOGI(log, "Relay: connected to %s%s", config.log_destination.c_str(), config.audio ? " (video + audio)" : " (video only)");
	return true;
}

void StreamRelay::CloseOutput()
{
	if(!fmt)
		return;
	if(header_written)
		av_write_trailer(fmt);
	if(fmt->pb)
		avio_closep(&fmt->pb);
	avformat_free_context(fmt);
	fmt = nullptr;
	video_stream = nullptr;
	audio_stream = nullptr;
	header_written = false;
}

bool StreamRelay::WriteFrame(const Frame &frame)
{
	if(!header_written)
	{
		if(!frame.keyframe)
			return true; // wait for a keyframe so viewers can start decoding
		AVDictionary *opts = nullptr;
		int err = avformat_write_header(fmt, &opts);
		av_dict_free(&opts);
		if(err < 0)
		{
			CHIAKI_LOGE(log, "Relay: cannot write stream header: %s", AvErr(err).c_str());
			return false;
		}
		header_written = true;
		first_frame_us = frame.time_us;
	}

	// The PS5 protocol has no timestamps: use the time the frame arrived, in 90 kHz
	int64_t pts = (frame.time_us - first_frame_us) * 90000 / US;
	if(pts <= last_pts)
		pts = last_pts + 1;
	last_pts = pts;

	AVPacket *pkt = av_packet_alloc();
	if(!pkt || av_new_packet(pkt, (int)frame.data.size()) < 0)
	{
		av_packet_free(&pkt);
		return true; // out of memory: drop this frame, keep the connection
	}
	memcpy(pkt->data, frame.data.data(), frame.data.size());
	pkt->stream_index = video_stream->index;
	pkt->pts = av_rescale_q(pts, AVRational{ 1, 90000 }, video_stream->time_base);
	pkt->dts = pkt->pts; // the PS5 does not send B-frames
	pkt->duration = av_rescale_q(90000 / fps, AVRational{ 1, 90000 }, video_stream->time_base);
	if(frame.keyframe)
		pkt->flags |= AV_PKT_FLAG_KEY;
	int err = av_write_frame(fmt, pkt);
	av_packet_free(&pkt);
	if(err < 0)
	{
		CHIAKI_LOGW(log, "Relay: connection lost: %s (reconnecting)", AvErr(err).c_str());
		return false;
	}
	return true;
}

bool StreamRelay::WriteAudio(const Frame &frame)
{
	if(!header_written || !audio_stream)
		return true; // the stream starts with a video keyframe; earlier audio is skipped

	// Same clock as video. chiaki's jitter buffer holds audio ~30 ms before handing it over,
	// so stamp it that much earlier to line it up with the picture.
	int64_t arrival = (frame.time_us - first_frame_us - (int64_t)config.audio_offset_ms * 1000) * 90000 / US;
	if(arrival < 0)
		return true;
	unsigned int rate = audio_rate.load();
	int64_t duration = (int64_t)audio_frame_size.load() * 90000 / (rate ? rate : 48000);

	// Audio needs evenly spaced timestamps: count packets, and only snap back to the clock
	// when it drifted more than 80 ms (lost packets, a stall)
	int64_t pts = audio_next_pts;
	if(pts < 0 || llabs(arrival - pts) > 90000 * 80 / 1000)
		pts = arrival;
	if(pts <= audio_last_pts)
		pts = audio_last_pts + 1;
	audio_last_pts = pts;
	audio_next_pts = pts + duration;

	AVPacket *pkt = av_packet_alloc();
	if(!pkt || av_new_packet(pkt, (int)frame.data.size()) < 0)
	{
		av_packet_free(&pkt);
		return true;
	}
	memcpy(pkt->data, frame.data.data(), frame.data.size());
	pkt->stream_index = audio_stream->index;
	pkt->pts = av_rescale_q(pts, AVRational{ 1, 90000 }, audio_stream->time_base);
	pkt->dts = pkt->pts;
	pkt->duration = av_rescale_q(duration, AVRational{ 1, 90000 }, audio_stream->time_base);
	pkt->flags |= AV_PKT_FLAG_KEY;
	int err = av_write_frame(fmt, pkt);
	av_packet_free(&pkt);
	if(err < 0)
	{
		CHIAKI_LOGW(log, "Relay: connection lost: %s (reconnecting)", AvErr(err).c_str());
		return false;
	}
	return true;
}

void StreamRelay::OpenIdrSocket()
{
	if(config.stats_only || config.idr_port <= 0)
		return;
	chiaki_socket_t s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if(CHIAKI_SOCKET_IS_INVALID(s))
	{
		CHIAKI_LOGW(log, "Relay: cannot create keyframe request socket");
		return;
	}
	sockaddr_in addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t)config.idr_port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // only this PC can ask
	if(bind(s, (sockaddr *)&addr, sizeof(addr)) != 0
			|| chiaki_socket_set_nonblock(s, true) != CHIAKI_ERR_SUCCESS)
	{
		CHIAKI_LOGW(log, "Relay: cannot listen for keyframe requests on 127.0.0.1:%d", config.idr_port);
		CHIAKI_SOCKET_CLOSE(s);
		return;
	}
	idr_socket = (intptr_t)s;
	CHIAKI_LOGI(log, "Relay: listening for keyframe requests on 127.0.0.1:%d (UDP)", config.idr_port);
}

void StreamRelay::CloseIdrSocket()
{
	if(idr_socket == -1)
		return;
	CHIAKI_SOCKET_CLOSE((chiaki_socket_t)idr_socket);
	idr_socket = -1;
}

bool StreamRelay::PollIdrSocket()
{
	if(idr_socket == -1)
		return false;
	bool requested = false;
	char buf[64];
	// Drain everything; many requests in a burst count as one
	for(int i = 0; i < 64; i++)
	{
		auto r = recv((chiaki_socket_t)idr_socket, (CHIAKI_SOCKET_BUF_TYPE)buf, sizeof(buf), 0);
		if(r < 0)
			break;
		requested = true;
	}
	return requested;
}

void StreamRelay::LogStats(int64_t now)
{
	if(now - stats_last_us < STATS_INTERVAL_US)
		return;
	uint64_t frames, keyframes, dropped;
	{
		std::lock_guard<std::mutex> lock(mutex);
		frames = stat_frames;
		keyframes = stat_keyframes;
		dropped = stat_dropped;
	}
	double minutes = (double)(now - stats_last_us) / (60.0 * US);
	CHIAKI_LOGI(log, "Relay stats: %.1f min, %llu frames, %llu keyframes from the PS5, %llu frames dropped for spectators",
			minutes,
			(unsigned long long)(frames - stats_last_frames),
			(unsigned long long)(keyframes - stats_last_keyframes),
			(unsigned long long)(dropped - stats_last_dropped));
	stats_last_us = now;
	stats_last_frames = frames;
	stats_last_keyframes = keyframes;
	stats_last_dropped = dropped;
}
