// SPDX-License-Identifier: LicenseRef-AGPL-3.0-only-OpenSSL

#ifndef CHIAKI_STREAMRELAY_H
#define CHIAKI_STREAMRELAY_H

#include <chiaki/common.h>
#include <chiaki/log.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

/**
 * Spectator relay: forwards the video the PS5 already encoded, without re-encoding,
 * to a media server (e.g. MediaMTX) over SRT/MPEG-TS, so friends can watch.
 *
 * Off by default. Turned on in the settings (server, path, user, password, passphrase, audio),
 * or with environment variables, which take priority over the settings:
 *   CHIAKI_RELAY_URL              destination, e.g. srt://127.0.0.1:8890?streamid=publish:jogo
 *                                 (unset = use the settings)
 *   CHIAKI_RELAY_STATS=1          only count keyframes and log them once a minute, send nothing
 *   CHIAKI_RELAY_IDR_COOLDOWN_S   minimum seconds between keyframe requests to the PS5 (default 5, minimum 2)
 *   CHIAKI_RELAY_IDR_INTERVAL_S   also request a keyframe every N seconds (default 0 = off)
 *   CHIAKI_RELAY_IDR_PORT         localhost UDP port where any datagram asks for a keyframe
 *                                 (default 9998, 0 = off). MediaMTX's runOnRead can poke it.
 *   CHIAKI_RELAY_QUEUE            frames the relay may hold before dropping (default 120)
 *   CHIAKI_RELAY_MAXBW_MBPS       SRT send cap in Mbit/s, added to srt:// URLs that lack maxbw
 *                                 (default 0 = no cap; useful when pushing to a remote VPS)
 *   CHIAKI_RELAY_AUDIO=0          send video only (default 1: the PS5's Opus audio goes along);
 *                                 with the settings, their "send audio" switch decides instead
 *   CHIAKI_RELAY_AUDIO_OFFSET_MS  how much earlier audio is stamped than it reaches the relay,
 *                                 to undo chiaki's audio jitter buffer (default 30)
 * The tuning variables (keyframes, queue, bandwidth, audio offset) apply in both cases.
 *
 * The one rule: the player's own stream comes first.
 * - Push() runs on the network thread and only copies the frame into a bounded queue.
 *   It never does I/O and never waits on the network; a full queue drops frames.
 * - All networking happens on a separate low priority worker thread.
 * - Keyframe requests go straight to the session (they never put the local decoder
 *   into "waiting for IDR"), are rate limited, and are held back while the player's
 *   own stream is losing frames. They are sent from Push(), i.e. from the network
 *   thread while video is flowing: before the stream connection exists, sending one
 *   would touch uninitialized state and crash.
 * - Repeated frame loss on the player's stream pauses the relay for a while.
 */
class StreamRelay
{
	public:
		/** What the player sees and changes in the settings */
		struct UserSettings
		{
			std::string server; // host:port, port 8890 if left out
			std::string path;
			std::string user;
			std::string password;
			std::string passphrase; // empty = no encryption, else 10 to 79 characters
			bool audio = true;
		};

		enum class Status
		{
			Connecting,   // first connection attempt
			Connected,    // the media server accepted the stream
			Reconnecting, // could not connect, or the connection dropped; retrying
			Paused,       // the player's own stream is losing frames, spectators wait
			StatsOnly     // CHIAKI_RELAY_STATS: counting only, nothing is sent
		};

		struct Config
		{
			std::string url;
			// SRT options passed apart from the URL, so they never need escaping and never show in logs
			std::string streamid;
			std::string passphrase;
			// Shown in logs instead of the URL: never contains passwords
			std::string log_destination;
			bool stats_only = false;
			int idr_cooldown_s = 5;
			int idr_interval_s = 0;
			int idr_port = 9998;
			size_t queue_frames = 120;
			int maxbw_mbps = 0;
			bool audio = true;
			int audio_offset_ms = 30;
		};

		/** Reads the environment. Returns false if the relay should stay off. */
		static bool ConfigFromEnv(Config *config);

		/**
		 * Builds the configuration from the settings (tuning still comes from the environment).
		 * Returns false and fills *error with a readable reason if a field is invalid.
		 */
		static bool ConfigFromUserSettings(const UserSettings &settings, Config *config, std::string *error);

		/**
		 * on_status is called from the relay's worker thread whenever the status changes;
		 * it must not block.
		 */
		StreamRelay(const Config &config, ChiakiCodec codec, unsigned int fps, ChiakiLog *log,
				std::function<void()> request_idr, std::function<void(Status)> on_status = {});
		~StreamRelay();

		StreamRelay(const StreamRelay &) = delete;
		StreamRelay &operator=(const StreamRelay &) = delete;

		/** Called from the video sample callback (network thread). Never blocks on I/O. */
		void Push(const uint8_t *buf, size_t buf_size, int32_t frames_lost);

		/** Called from the audio sink (network thread) with one Opus packet; NULL = lost packet. */
		void PushAudio(const uint8_t *buf, size_t buf_size);

		/** Called when the PS5 announces its audio format. */
		void SetAudioHeader(unsigned int channels, unsigned int rate, unsigned int frame_size);

		/** Stops the worker. After this, Push() only drops. Safe to call more than once. */
		void Stop();

	private:
		struct Frame
		{
			std::vector<uint8_t> data;
			int64_t time_us = 0;
			bool keyframe = false;
			bool audio = false;
		};

		void WorkerLoop();
		bool OpenOutput();
		void CloseOutput();
		bool WriteFrame(const Frame &frame);
		bool WriteAudio(const Frame &frame);
		bool MaybeRequestIdr(int64_t now_us, int64_t host_loss_last_us);
		bool PollIdrSocket();
		void OpenIdrSocket();
		void CloseIdrSocket();
		void LogStats(int64_t now_us);
		void ReportStatus(Status status);

		Config config;
		ChiakiCodec codec;
		unsigned int fps;
		ChiakiLog *log;
		std::function<void()> request_idr;
		std::function<void(Status)> on_status;

		// shared between Push() and the worker, guarded by mutex (held only for O(1) queue ops)
		std::mutex mutex;
		std::condition_variable cond;
		std::deque<Frame> queue;
		bool stop = false;
		bool resync = true; // drop until a keyframe, after start, overflow or pause
		std::vector<uint8_t> param_sets; // latest SPS/PPS(/VPS) seen
		int64_t host_loss_last_us = 0;
		std::deque<int64_t> host_loss_events;
		int64_t paused_until_us = 0;
		bool pause_started = false;
		bool want_idr = true;
		std::atomic<bool> output_ready{false};
		// Set by the worker, consumed by Push(): the keyframe request is sent from the
		// network thread, the only place where the stream connection is known to be up
		std::atomic<bool> idr_request_due{false};

		// stats (written in Push under mutex, read by worker under mutex)
		uint64_t stat_frames = 0;
		uint64_t stat_keyframes = 0;
		uint64_t stat_dropped = 0;

		// worker-only state
		std::thread worker;
		std::atomic<bool> interrupt{false};
		struct AVFormatContext *fmt = nullptr;
		struct AVStream *video_stream = nullptr;
		struct AVStream *audio_stream = nullptr;
		int64_t audio_next_pts = -1;
		int64_t audio_last_pts = -1;
		std::atomic<unsigned int> audio_channels{2};
		std::atomic<unsigned int> audio_rate{48000};
		std::atomic<unsigned int> audio_frame_size{480};
		bool header_written = false;
		int64_t first_frame_us = -1;
		int64_t last_pts = -1;
		int64_t reconnect_at_us = 0;
		int64_t idr_last_us = 0;
		int64_t idr_periodic_last_us = 0;
		int64_t stats_last_us = 0;
		uint64_t stats_last_frames = 0;
		uint64_t stats_last_keyframes = 0;
		uint64_t stats_last_dropped = 0;
		intptr_t idr_socket = -1;
		bool connect_failed = false;
		bool status_reported = false;
		Status last_status = Status::Connecting;
};

/** Exposed for tests: true if the Annex-B buffer contains a keyframe (IDR/IRAP) slice. */
bool StreamRelayIsKeyframe(const uint8_t *buf, size_t size, bool hevc);
/** Exposed for tests: true if the buffer has parameter sets but no picture data. */
bool StreamRelayIsParamSetsOnly(const uint8_t *buf, size_t size, bool hevc);
/** Exposed for tests: the URL with the passphrase and the streamid password replaced by "***". */
std::string StreamRelayRedactUrl(const std::string &url);

#endif // CHIAKI_STREAMRELAY_H
