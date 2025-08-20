#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <pthread.h>
#include <time.h>
#include <signal.h>
#include <errno.h>

#include <sys/stat.h>
#include <sys/types.h>
#include <stdarg.h>
#include <time.h>

#define LOG_LEVEL_ERROR 1
#define LOG_LEVEL_INFO  2
#define LOG_LEVEL_DEBUG 3

#define RESET_CMD "RESET\n"

static FILE *log_file = NULL;
static int log_level = LOG_LEVEL_INFO;
static pthread_mutex_t log_mutex = PTHREAD_MUTEX_INITIALIZER;

#define LOG_ERR(fmt, ...) do { \
    if (log_file && log_level >= LOG_LEVEL_ERROR) { \
        time_t now = time(NULL); \
        struct tm tm_info; \
        localtime_r(&now, &tm_info); \
        char ts[20]; \
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_info); \
        pthread_mutex_lock(&log_mutex); \
        fprintf(log_file, "[%s][ERROR] " fmt "\n", ts, ##__VA_ARGS__); \
        fflush(log_file); \
        pthread_mutex_unlock(&log_mutex); \
    } \
} while (0)

#define LOG_INFO(fmt, ...) do { \
    if (log_file && log_level >= LOG_LEVEL_INFO) { \
        time_t now = time(NULL); \
        struct tm tm_info; \
        localtime_r(&now, &tm_info); \
        char ts[20]; \
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_info); \
        pthread_mutex_lock(&log_mutex); \
        fprintf(log_file, "[%s][INFO] " fmt "\n", ts, ##__VA_ARGS__); \
        fflush(log_file); \
        pthread_mutex_unlock(&log_mutex); \
    } \
} while (0)

#define LOG_WARN(fmt, ...) do { \
    if (log_file && log_level >= LOG_LEVEL_INFO) { \
        time_t now = time(NULL); \
        struct tm tm_info; \
        localtime_r(&now, &tm_info); \
        char ts[20]; \
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_info); \
        pthread_mutex_lock(&log_mutex); \
        fprintf(log_file, "[%s][WARN] " fmt "\n", ts, ##__VA_ARGS__); \
        fflush(log_file); \
        pthread_mutex_unlock(&log_mutex); \
    } \
} while (0)

#define LOG_DEBUG(fmt, ...) do { \
    if (log_file && log_level >= LOG_LEVEL_DEBUG) { \
        time_t now = time(NULL); \
        struct tm tm_info; \
        localtime_r(&now, &tm_info); \
        char ts[20]; \
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_info); \
        pthread_mutex_lock(&log_mutex); \
        fprintf(log_file, "[%s][DEBUG] " fmt "\n", ts, ##__VA_ARGS__); \
        fflush(log_file); \
        pthread_mutex_unlock(&log_mutex); \
    } \
} while (0)

#define UART_DEVICE "/dev/ttyS3"
#define CONFIG_FILE "/root/config.txt"
#define BAUDRATE B115200
#define BUF_SIZE 256
#define MAX_LORA_PAYLOAD_LEN 64
#define MAX_CAM_PER_RADAR 3
#define MAX_RADARS 2

#define PERSON_FILE_1 "/home/person_1.txt"
#define PERSON_FILE_2 "/home/person_2.txt"
#define PERSON_FILE_3 "/home/person_3.txt"
#define AUDIO_FOLDER  "/home/Audio_video"
#define VIDEO_NUMBER  "/home/niyas/video_counter.txt"

#define LOG_FOLDER_PATH "/var/log/my_services"
#define LOG_FILE_PATH "/var/log/my_services/radar_trigger.log"

#define VIDEO_PREFIX "video"
#define VIDEO_EXT ".mkv"
#define VIDEO_DIR "/home/niyas"
#define COPY_DEST_DIR "/home/niyas/radar_trigger"
#define COPY_WAIT_SECONDS 30

#define FORMAT_PATH(buf, size, dir, filename) \
    snprintf(buf, size, "%s/%s", dir, filename)

#define ENSURE_DIR_EXISTS(path) mkdir(path, 0777)

static int uart_fd = -1;
static pthread_t uart_thread;
static volatile sig_atomic_t keep_running = 1;

static const uint8_t CONFIG_DEVICES[2][8] = {
    {0x00, 0x80, 0xE1, 0x15, 0x06, 0x1D, 0x9E, 0xE7}, // Device 1 EUI-64 - ST-lINK - 03
    {0x00, 0x80, 0xE1, 0x15, 0x06, 0x1D, 0x9F, 0x5F}  // Device 2 EUI-64 - ST-LINK - 01
};

typedef struct {
    uint8_t radar_id[8];              // EUI-64 ID
    char cams[MAX_CAM_PER_RADAR][8];  // CAM0, CAM1...
    int cam_count;
} RadarConfig;

RadarConfig radar_configs[MAX_RADARS];

typedef enum {
    FRAME_HEARTBEAT        = 0x01,
    FRAME_TIMESTAMP_REQ    = 0x02,
    FRAME_TIMESTAMP_RESP   = 0x03,
    FRAME_TRIGGER          = 0x04,
    FRAME_ACK              = 0x05
} FrameType;

typedef struct {
    FrameType type;
    uint8_t eui64[8];    // STM32 EUI-64
    uint32_t timestamp;  // Unix timestamp
    union {
        struct {
            uint8_t battery;   // % battery
            uint8_t status;    // e.g., 0 = OK, 1 = Warning
        } heartbeat;

        struct {
            uint8_t trigger_id;
        } trigger;

        struct {
            uint8_t ack_type;
            uint8_t status_code;
        } ack;
    } payload;
} LoRaFrame;

typedef struct {
     uint8_t buffer[MAX_LORA_PAYLOAD_LEN];
     uint8_t length;
 } EncodedLoRaFrame;
 
 typedef struct {
    char cam_str[8];       // e.g., "CAM1"
    char index_str[4];     // e.g., "18"
} VideoEntry;
 
/* Function prototypes */
static void get_utc_timestamp(char *buf, size_t buf_size) ;
static void sendAckFrame(const uint8_t *device_id);
bool check_ID_and_send_ack(const uint8_t *eui64);
bool decode_lora_frame(const uint8_t *buffer, size_t length, LoRaFrame *frame);
static int read_all_video_counters(VideoEntry *entries, int max_entries);
static void *trigger_handler_thread(void *arg);

/* Function related to reading and copying current recording video*/
/*
 * find_radar_index_by_eui: Searches for a radar configuration matching the given EUI-64.
 *
 * Parameters:
 *   eui64 - Pointer to 8-byte EUI-64 to search for.
 *
 * Returns:
 *   Index (0-based) of the matching radar, or -1 if not found.
 */
static int find_radar_index_by_eui(const uint8_t *eui64) {
    for (int i = 0; i < MAX_RADARS; ++i) {
        if (memcmp(radar_configs[i].radar_id, eui64, 8) == 0) {
            LOG_DEBUG("Radar EUI-64 matched at index %d", i);
            return i;
        }
    }
    LOG_DEBUG("Radar EUI-64 not found in configurations");
    return -1;
}

static int read_all_video_counters(VideoEntry *entries, int max_entries) {
    FILE *fp = fopen(VIDEO_NUMBER, "r");
    if (!fp) {
        LOG_ERR("Failed to open video_counter.txt (%s)", VIDEO_NUMBER);
        return -1;
    }

    LOG_DEBUG("Reading video counters from %s", VIDEO_NUMBER);
    int count = 0;
    char line[64];
    while (fgets(line, sizeof(line), fp) && count < max_entries) {
        int cam_id, index;
        if (sscanf(line, "video_%d_%d", &cam_id, &index) == 2) {
            snprintf(entries[count].cam_str, sizeof(entries[count].cam_str), "CAM%d", cam_id - 1);
            snprintf(entries[count].index_str, sizeof(entries[count].index_str), "%02d", index);
            LOG_DEBUG("Parsed video entry: %s index %s", entries[count].cam_str, entries[count].index_str);
            count++;
        } else {
            LOG_WARN("Malformed line in %s: '%s'", VIDEO_NUMBER, line);
        }
    }

    LOG_INFO("Total video counters read: %d", count);
    fclose(fp);
    return count;
}


/*
 * is_video_in_person_files: Checks if a video file is listed in any known person files.
 *
 * Parameters:
 *   video_filename - The video file name to search for (e.g., "video_2_03").
 *
 * Returns:
 *   1 if found in any file, 0 if not found.
 */
static int is_video_in_person_files(const char *video_filename) {
    const char *files[] = {PERSON_FILE_1, PERSON_FILE_2, PERSON_FILE_3};
    char line[128];

    LOG_DEBUG("Checking if video '%s' exists in person files", video_filename);

    for (int i = 0; i < 3; ++i) {
        FILE *pf = fopen(files[i], "r");
        if (!pf) {
            LOG_WARN("Could not open person file: %s", files[i]);
            continue;
        }

        while (fgets(line, sizeof(line), pf)) {
            if (strstr(line, video_filename)) {
                fclose(pf);
                return 1; // Found
            }
        }
        fclose(pf);
        
    }
    LOG_DEBUG("Video '%s' not found in person files", video_filename);
    return 0; // Not found
}


typedef struct {
    char filename[64];         // original filename: video_1_69.mkv
    char renamed_filename[64]; // new name before copying
    char src[128];             // /home/niyas/video_1_69.mkv
    char dest[128];            // /home/radar_trigger/video_CAM1_69.mkv (for example)
} PendingCopy;


static void formatted_ts_for_filename(char *buf, size_t buf_size, char *section) {
    time_t now = time(NULL);
    struct tm *utc = gmtime(&now);

    *section = (utc->tm_sec < 30) ? '0' : '1';
    strftime(buf, buf_size, "%Y-%m-%d_%H-%M", utc);  // Format: YYYY-MM-DD_HH-MM

    LOG_DEBUG("Formatted timestamp for filename: %s, section: %c", buf, *section);
}

void format_filename_from_cam(char *buf, size_t size, const char *cam_str, const char *index_str) {
    int cam_id = atoi(&cam_str[3]);  // Extract number from "CAM0", "CAM1", etc.
    snprintf(buf, size, "video_%d_%s.mkv", cam_id + 1, index_str);
    
    LOG_DEBUG("Formatted filename from cam: %s, index: %s -> %s", cam_str, index_str, buf);
}

static int safe_copy_file(const char *src_path, const char *dst_path) {
    int src_fd = open(src_path, O_RDONLY);
    if (src_fd < 0) {
        LOG_ERR("open(src) failed for %s: %s", src_path, strerror(errno));
        return -1;
    }

    // Ensure destination directory exists
    ENSURE_DIR_EXISTS(COPY_DEST_DIR);

    int dst_fd = open(dst_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (dst_fd < 0) {
        LOG_ERR("open(dst) failed for %s: %s", dst_path, strerror(errno));
        close(src_fd);
        return -1;
    }

    char buffer[64 * 1024];
    ssize_t bytes_read;
    while ((bytes_read = read(src_fd, buffer, sizeof(buffer))) > 0) {
        char *out_ptr = buffer;
        ssize_t remaining = bytes_read;
        while (remaining > 0) {
            ssize_t written = write(dst_fd, out_ptr, (size_t)remaining);
            if (written < 0) {
                LOG_ERR("write failed to %s: %s", dst_path, strerror(errno));
                close(src_fd);
                close(dst_fd);
                return -1;
            }
            remaining -= written;
            out_ptr += written;
        }
    }

    if (bytes_read < 0) {
        LOG_ERR("read failed from %s: %s", src_path, strerror(errno));
        close(src_fd);
        close(dst_fd);
        return -1;
    }

    if (fsync(dst_fd) != 0) {
        LOG_WARN("fsync failed for %s: %s", dst_path, strerror(errno));
    }

    close(src_fd);
    close(dst_fd);
    return 0;
}

int collect_pending_video_copies(PendingCopy *pending, int max_pending,
                                 const VideoEntry *video_entries, int video_count,
                                 const char (*cams)[8], int cam_count) {
    int pending_count = 0;

    char timestamp[32];
    char section;
    formatted_ts_for_filename(timestamp, sizeof(timestamp), &section);
    LOG_DEBUG("Collecting pending video copies for timestamp: %s, section: %c", timestamp, section);

    for (int i = 0; i < video_count; ++i) {
        for (int j = 0; j < cam_count; ++j) {
            if (strcmp(cams[j], video_entries[i].cam_str) != 0)
                continue;

            char filename[64];
            format_filename_from_cam(filename, sizeof(filename), video_entries[i].cam_str, video_entries[i].index_str);

            if (is_video_in_person_files(filename)) {
                LOG_DEBUG("Skipped: %s already listed in person files", filename);
                continue;
            }

            char audio_path[128];
            FORMAT_PATH(audio_path, sizeof(audio_path), AUDIO_FOLDER, filename);
            if (access(audio_path, F_OK) == 0) {
                LOG_DEBUG("Skipped: %s already exists in %s", filename, AUDIO_FOLDER);
                continue;
            }

            if (pending_count >= max_pending) {
                LOG_ERR("Too many pending files to copy. Increase limit.");
                return pending_count;
            }

            strncpy(pending[pending_count].filename, filename, sizeof(pending[pending_count].filename) - 1);
            pending[pending_count].filename[sizeof(pending[pending_count].filename) - 1] = '\0';

            int cam_num = atoi(&(video_entries[i].cam_str[3]));

            snprintf(pending[pending_count].renamed_filename,
                     sizeof(pending[pending_count].renamed_filename),
                     "CAM%d-Radar-%s_%c.mkv", cam_num, timestamp, section);

            FORMAT_PATH(pending[pending_count].src, sizeof(pending[pending_count].src), VIDEO_DIR, filename);
            FORMAT_PATH(pending[pending_count].dest, sizeof(pending[pending_count].dest),
                        COPY_DEST_DIR, pending[pending_count].renamed_filename);

            LOG_DEBUG("Pending copy: %s -> %s", pending[pending_count].src, pending[pending_count].dest);
            ++pending_count;
        }
    }

    LOG_INFO("Total pending files collected: %d", pending_count);
    return pending_count;
}

void perform_video_copies(PendingCopy *pending, int count) {
    if (count == 0) {
        LOG_INFO("No video files to copy.");
        return;
    }

    ENSURE_DIR_EXISTS(COPY_DEST_DIR);

    LOG_INFO("Waiting %d seconds before copying %d video files...", COPY_WAIT_SECONDS, count);
    sleep(COPY_WAIT_SECONDS);

    for (int i = 0; i < count; ++i) {
        LOG_DEBUG("Copying %s -> %s", pending[i].src, pending[i].dest);

        int ret = safe_copy_file(pending[i].src, pending[i].dest);

        if (ret == 0) {
            LOG_INFO("Copied %s as %s to %s",
                pending[i].filename,
                pending[i].renamed_filename,
                COPY_DEST_DIR);
        } else {
             LOG_ERR("Failed to copy video file: %s -> %s",
                    pending[i].src,
                    pending[i].dest);
        }
    }
}

/* Function defenitions of Configuration parsing*/

/*
 * hex_string_to_bytes: Converts a 16-character hex string to 8 bytes.
 *
 * Parameters:
 *   hex_str - Input hex string (must be at least 16 characters).
 *   out     - Output buffer (must be at least 8 bytes).
 */
void hex_string_to_bytes(const char *hex_str, uint8_t *out) {
    for (int i = 0; i < 8; i++) {
        sscanf(hex_str + i * 2, "%2hhx", &out[i]);
    }
}

/*
 * parse_camera_list: Parses a comma-separated list of camera IDs and stores them in a radar config.
 *
 * Parameters:
 *   cam_str - Comma-separated string of camera names (e.g., "cam1,cam2").
 *   radar   - Pointer to RadarConfig struct to populate.
 *
 * Updates:
 *   - radar->cams[]: Filled with parsed camera IDs normalized to "CAM<index>"
 *   - radar->cam_count: Set to number of valid cameras parsed (up to MAX_CAM_PER_RADAR)
 */
void parse_camera_list(const char *cam_str, RadarConfig *radar) {
    radar->cam_count = 0;
    LOG_DEBUG("Parsing camera list: %s", cam_str);

    const char *start = cam_str;
    while (*start && radar->cam_count < MAX_CAM_PER_RADAR) {
        const char *comma = strchr(start, ',');
        size_t len = comma ? (size_t)(comma - start) : strlen(start);

        if (len > 0 && len < sizeof(radar->cams[0])) {
            char token[16];
            size_t copy_len = len < sizeof(token) - 1 ? len : sizeof(token) - 1;
            memcpy(token, start, copy_len);
            token[copy_len] = '\0';

            // Normalize to uppercase and ensure format CAM<digits>
            for (char *p = token; *p; ++p) {
                if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
            }

            int num = -1;
            if (sscanf(token, "CAM%d", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAM_%d", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA%d", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAM%d_", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAM%d,%*s", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAM%d %*s", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA %d", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA_%d", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA%d_", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA%d %*s", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA %d %*s", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else if (sscanf(token, "CAMERA_%d %*s", &num) == 1 && num >= 0) {
                snprintf(radar->cams[radar->cam_count], sizeof(radar->cams[0]), "CAM%d", num);
                LOG_DEBUG("Added camera %d: %s", radar->cam_count, radar->cams[radar->cam_count]);
                radar->cam_count++;
            } else {
                LOG_WARN("Skipped invalid or too-long camera entry at position %d", radar->cam_count);
            }
        } else {
            LOG_WARN("Skipped invalid or too-long camera entry at position %d", radar->cam_count);
        }

        if (!comma)
            break;
        start = comma + 1;
    }
    LOG_INFO("Total cameras parsed: %d", radar->cam_count);
}

/*
 * parse_config_file: Reads radar and camera config from a file.
 * 
 * Parameters:
 *   filename - Path to the config file.
 * 
 * Populates global radar_configs[0] and radar_configs[1].
 */
void parse_config_file(const char *filename) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        LOG_ERR("Failed to open config file: %s", filename);
        perror("fopen");
        return;
    }

    char line[128];
    while (fgets(line, sizeof(line), file)) {
        line[strcspn(line, "\r\n")] = 0; // remove newline

        if (strncmp(line, "RADAR1=", 7) == 0) {
            hex_string_to_bytes(line + 7, radar_configs[0].radar_id);
            LOG_DEBUG("Configured RADAR1 ID.");
        } else if (strncmp(line, "RADAR1_CAMS=", 12) == 0) {
            parse_camera_list(line + 12, &radar_configs[0]);
        } else if (strncmp(line, "RADAR2=", 7) == 0) {
            hex_string_to_bytes(line + 7, radar_configs[1].radar_id);
            LOG_DEBUG("Configured RADAR2 ID.");
        } else if (strncmp(line, "RADAR2_CAMS=", 12) == 0) {
            parse_camera_list(line + 12, &radar_configs[1]);
        } else if (strncmp(line, "LOG_LEVEL=", 10) == 0) {
            log_level = atoi(line + 10);
            if (log_level < LOG_LEVEL_ERROR || log_level > LOG_LEVEL_DEBUG) {
                LOG_WARN("Invalid LOG_LEVEL %d in config, resetting to INFO", log_level);
                log_level = LOG_LEVEL_INFO;
            } else {
                LOG_INFO("Configured LOG_LEVEL: %d", log_level);
            }
        }
    }

    fclose(file);
    LOG_INFO("Finished parsing config file");
}

/*
 * print_radar_configs: Displays the configured radar IDs and their mapped cameras.
 *
 * Reads from the global radar_configs[] array and prints each radar's ID and associated cameras.
 * Intended for verification after parsing the configuration file.
 */
void print_radar_configs() {
    LOG_INFO("Printing radar configurations");

    for (int i = 0; i < MAX_RADARS; i++) {
        char radar_id_str[17] = {0};  // 8 bytes * 2 chars per byte + null terminator
        for (int j = 0; j < 8; j++) {
            sprintf(&radar_id_str[j * 2], "%02X", radar_configs[i].radar_id[j]);
        }
        LOG_INFO("Radar %d ID: %s", i + 1, radar_id_str);

        LOG_INFO("Radar %d Mapped Cams (%d):", i + 1, radar_configs[i].cam_count);
        for (int j = 0; j < radar_configs[i].cam_count; j++) {
            LOG_INFO("Cam: %s", radar_configs[i].cams[j]);
        }
    }

    LOG_INFO("Done printing radar configurations");
}
/* Function defenitions of UART_STM32_data*/
static void handle_sigint(int sig) {
    (void)sig;
    // Async-signal-safe: only set a flag
    keep_running = 0;
}

/*
 * get_utc_timestamp: Generates a UTC timestamp string in the format YYYYMMDDHHMMSS.
 *
 * Parameters:
 *   buf      - Output buffer to store the timestamp string.
 *   buf_size - Size of the output buffer.
 */
static void get_utc_timestamp(char *buf, size_t buf_size) {
    time_t now = time(NULL);
    struct tm *utc = gmtime(&now);
    if (utc) {
        strftime(buf, buf_size, "%Y%m%d%H%M%S", utc);
        LOG_DEBUG("Generated UTC timestamp string: %s", buf);
    } else {
        LOG_ERR("Failed to generate UTC timestamp (gmtime returned NULL)");
    }
}
/*
 * GetUnixTimestamp: Returns the current UTC time as a 32-bit UNIX timestamp.
 *
 * Returns:
 *   Current time in seconds since epoch (UTC).
 */
static uint32_t GetUnixTimestamp(void) {
    time_t now = time(NULL);
    LOG_DEBUG("Generated Unix timestamp: %u", (uint32_t)now);
    return (uint32_t)now;
}

/*
 * check_ID_and_send_ack: Verifies if the given EUI-64 matches a known radar, and sends ACK if matched.
 *
 * Parameters:
 *   eui64 - Pointer to 8-byte EUI-64 to check.
 *
 * Returns:
 *   true  - if the radar ID matched and ACK was sent.
 *   false - if no match was found.
 */
bool check_ID_and_send_ack(const uint8_t *eui64) {
    for (int i = 0; i < MAX_RADARS; ++i) {
        if (memcmp(eui64, radar_configs[i].radar_id, 8) == 0) {
            sendAckFrame(eui64);
            return true;
        }
    }
    LOG_WARN("No matching radar ID found for ACK.");
    return false;
}

uint8_t encode_lora_frame(const LoRaFrame *frame, uint8_t *buffer) {
    uint8_t index = 0;

    buffer[index++] = (uint8_t)frame->type;

    memcpy(&buffer[index], frame->eui64, 8);
    index += 8;

    buffer[index++] = (uint8_t)(frame->timestamp & 0xFF);
    buffer[index++] = (uint8_t)((frame->timestamp >> 8) & 0xFF);
    buffer[index++] = (uint8_t)((frame->timestamp >> 16) & 0xFF);
    buffer[index++] = (uint8_t)((frame->timestamp >> 24) & 0xFF);

    switch (frame->type) {
        case FRAME_HEARTBEAT:
            buffer[index++] = frame->payload.heartbeat.battery;
            buffer[index++] = frame->payload.heartbeat.status;
            break;

        case FRAME_TRIGGER:
            buffer[index++] = frame->payload.trigger.trigger_id;
            break;

        case FRAME_ACK:
            buffer[index++] = frame->payload.ack.ack_type;
            buffer[index++] = frame->payload.ack.status_code;
            break;

        case FRAME_TIMESTAMP_REQ:
        case FRAME_TIMESTAMP_RESP:
            // No additional payload
            break;
        default:
            LOG_ERR("Unknown frame type in encoder: 0x%02X", frame->type);
            break;
    }

    LOG_DEBUG("Encoded LoRa frame: type=0x%02X, total_bytes=%d", frame->type, index);
    return index;  // return total bytes encoded
}

static void sendAckFrame(const uint8_t *device_id)
{
    LOG_INFO("Sending ACK Frame");

    LoRaFrame frame = {
        .type = FRAME_ACK,
        .timestamp = GetUnixTimestamp(),
        .payload.ack.ack_type = 1,     // customize if needed
        .payload.ack.status_code = 2   // customize if needed
    };

    // Set the given EUI-64 into the frame
    memcpy(frame.eui64, device_id, 8);

    EncodedLoRaFrame encoded;
    encoded.length = encode_lora_frame(&frame, encoded.buffer);

    char logStr[3 * MAX_LORA_PAYLOAD_LEN + 1] = {0};
    char *p = logStr;
    for (uint8_t i = 0; i < encoded.length; i++) {
        p += sprintf(p, "%02X ", encoded.buffer[i]);
    }

    LOG_DEBUG("ACK Frame Bytes: %s", logStr);

    if (uart_fd < 0) {
        LOG_ERR("UART not initialized!");
        return;
    }

    // Send over UART
    ssize_t sent = write(uart_fd, encoded.buffer, encoded.length);
    if (sent == encoded.length) {
        LOG_INFO("ACK frame sent successfully");
    } else {
        perror("UART write failed");
        LOG_ERR("Failed to send complete ACK frame (sent: %zd / expected: %d)", sent, encoded.length);
    }
}

/*
 * decode_lora_frame: Parses a raw LoRa frame buffer into a structured LoRaFrame.
 *
 * Parameters:
 *   buffer - Input buffer containing raw frame data.
 *   length - Length of the input buffer.
 *   frame  - Output pointer to store the decoded frame.
 *
 * Returns:
 *   true  - if decoding was successful and valid for the frame type.
 *   false - if frame is too short or of unknown/invalid type.
 */
bool decode_lora_frame(const uint8_t *buffer, size_t length, LoRaFrame *frame) {
    if (length < 13)
    {
      LOG_WARN("Frame decode failed: length too short (%zu bytes)", length);
      return false;  // Minimum length: type (1) + eui64 (8) + timestamp (4)
    }

    size_t index = 0;

    frame->type = (FrameType)buffer[index++];

    memcpy(frame->eui64, &buffer[index], 8);
    index += 8;

    frame->timestamp = (uint32_t)buffer[index]
                     | ((uint32_t)buffer[index + 1] << 8)
                     | ((uint32_t)buffer[index + 2] << 16)
                     | ((uint32_t)buffer[index + 3] << 24);
    index += 4;

    switch (frame->type) {
        case FRAME_HEARTBEAT:
            if (length < index + 2) {
                LOG_WARN("Incomplete HEARTBEAT payload");
                return false;
            }
            frame->payload.heartbeat.battery = buffer[index++];
            frame->payload.heartbeat.status  = buffer[index++];
            break;

        case FRAME_TRIGGER:
            if (length < index + 1) {
                LOG_WARN("Incomplete TRIGGER payload");
                return false;
            }
            frame->payload.trigger.trigger_id = buffer[index++];
            break;

        case FRAME_ACK:
            if (length < index + 2) {
                LOG_WARN("Incomplete ACK payload");
                return false;
            }
            frame->payload.ack.ack_type    = buffer[index++];
            frame->payload.ack.status_code = buffer[index++];
            break;

        case FRAME_TIMESTAMP_REQ:
        case FRAME_TIMESTAMP_RESP:
            // No payload
            break;

        default:
            LOG_WARN("Unknown frame type: 0x%02X", frame->type);
            return false;  // Unknown frame type
    }

    LOG_DEBUG("Frame decoded successfully (type: 0x%02X, total length: %zu)", frame->type, length);
    return true;
}

/*
 * init_uart: Opens and configures the UART device with standard serial settings.
 *
 * Parameters:
 *   device - UART device path (e.g., "/dev/ttyS3").
 *
 * Returns:
 *   File descriptor on success,
 *  -1 on failure to open or configure UART.
 */
static int init_uart(const char *device) {
    int fd = open(device, O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0) {
        LOG_ERR("Failed to open UART device %s: %s", device, strerror(errno));
        return -1;
    }

    LOG_INFO("UART device %s opened (fd = %d)", device, fd);

    struct termios options;
    tcgetattr(fd, &options);

    cfsetispeed(&options, BAUDRATE);
    cfsetospeed(&options, BAUDRATE);

    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag |= CREAD | CLOCAL;
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_oflag &= ~OPOST;

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 5; // 500ms timeout

    tcsetattr(fd, TCSANOW, &options);
    return fd;
}

void *trigger_handler_thread(void *arg) {
    LoRaFrame *frame = (LoRaFrame *)arg;

    if (!frame) {
        LOG_ERR("Trigger handler received NULL frame pointer");
        return NULL;
    }
    int radar_idx = find_radar_index_by_eui(frame->eui64);
    if (radar_idx < 0) {
        LOG_ERR("Unexpected: Radar ID invalid in trigger handler");
        free(frame);
        return NULL;
    }
    check_ID_and_send_ack(frame->eui64);

    VideoEntry video_entries[10];
    int video_count = read_all_video_counters(video_entries, 10);
    if (video_count <= 0) {
        LOG_ERR("Failed to read video_counter.txt");
        free(frame);
        return NULL;
    }
    LOG_DEBUG("Found %d video entries", video_count);

    PendingCopy pending[10];
    int pending_count = collect_pending_video_copies(
        pending, 10, video_entries, video_count,
        radar_configs[radar_idx].cams, radar_configs[radar_idx].cam_count
    );

    perform_video_copies(pending, pending_count);
    
    free(frame);
    LOG_DEBUG("Trigger processing completed for radar index: %d", radar_idx);
    return NULL;
}

/*
 * uart_thread_func: Thread routine for handling UART input and dispatching actions.
 *
 * Continuously reads from UART, decodes incoming LoRa frames, and processes them
 * based on frame type (heartbeat, trigger, timestamp request, etc.).
 *
 * Returns:
 *   NULL (runs in background thread while keep_running is true).
 */
static void *uart_thread_func(void *arg) {
    (void)arg;
    if (uart_fd < 0) {
        LOG_ERR("UART not initialized! Exiting UART thread.");
        return NULL;
    }
    LOG_INFO("UART thread started");

    uint8_t buffer[BUF_SIZE];
    while (keep_running) {
        memset(buffer, 0, sizeof(buffer));
        ssize_t received = read(uart_fd, buffer, sizeof(buffer));
        if (received > 0) {
           LOG_DEBUG("Raw Data (%zd bytes):", received);
           for (ssize_t i = 0; i < received; ++i) {
               printf(" %02X", buffer[i]);
           }
           printf("\n");

           // Check for plain text timestamp request
           if ((size_t)received >= 6 && strncmp((char *)buffer, "TS_REQ", 6) == 0) {
               char ts_str[20];
               get_utc_timestamp(ts_str, sizeof(ts_str));  // Format: "YYYYMMDDHHMMSS"

               ssize_t sent = write(uart_fd, ts_str, 14);  // Send 14 bytes (no \n or framing)
               if (sent == 14) {
                   LOG_INFO("Sent plain timestamp string: %s", ts_str);
               } else {
                   LOG_ERR("Failed to send timestamp to STM32");
               }
               continue;  // Skip LoRa decoding
           }
           else if (strncmp((char *)buffer, "RID_REQ", 7) == 0)
           {
               LOG_INFO("RID_REQ command received. Sending radar IDs...");

               // Build response string
               char response[128] = "RADARS:";
               for (int i = 0; i < MAX_RADARS; i++) {
                   char id_str[17] = {0};
                   for (int j = 0; j < 8; j++) {
                       sprintf(&id_str[j * 2], "%02X", radar_configs[i].radar_id[j]);
                   }
                   strcat(response, id_str);
                   if (i < MAX_RADARS - 1) {
                       strcat(response, ",");
                   }
               }

               ssize_t sent = write(uart_fd, response, strlen(response));  // Send RADARS:<ID1>,<ID2> string to STM32
               if (sent == (ssize_t)strlen(response)) {
                   LOG_INFO("Sent radar ID response: %s", response);
               } else {
                   LOG_ERR("Failed to send radar IDs to STM32");
               }
  
           }

           LoRaFrame frame;
           if (decode_lora_frame(buffer, (size_t)received, &frame)) 
           {
               LOG_INFO("Decoded Frame Type: 0x%02X", frame.type);

               char eui64_str[3*8] = {0};
               char *p = eui64_str;
               for(int i=0; i<8; i++) {
                   p += sprintf(p, "%02X", frame.eui64[i]);
                   if (i < 7) *p++ = ':';
               }
               LOG_INFO("EUI-64: %s", eui64_str);
               
               LOG_INFO("Timestamp (raw): %u", frame.timestamp);

               // Convert timestamp
               time_t ts = (time_t)frame.timestamp;
               struct tm *tm_info = localtime(&ts);
               char time_str[20];

               if (tm_info != NULL) {
                   strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", tm_info);
                   LOG_INFO("Timestamp (formatted): %s", time_str);
               } else {
                   LOG_INFO("Invalid timestamp: %u", frame.timestamp);
               }


               switch (frame.type) {
                   case FRAME_HEARTBEAT:
                       LOG_INFO("HEARTBEAT From: %02X:%02X:%02X:%02X... Battery: %u%%, Status: %u",
                               frame.eui64[4], frame.eui64[5],
                               frame.eui64[6], frame.eui64[7],
                               frame.payload.heartbeat.battery,
                               frame.payload.heartbeat.status);
                       break;

                   case FRAME_TIMESTAMP_REQ: {
                       LOG_INFO("Received Timestamp Request from: ");
                       for (int i = 0; i < 8; ++i) {
                           printf("%02X", frame.eui64[i]);
                           if (i != 7) printf(":");
                       }
                       printf("\n");
                   
                       // Prepare timestamp response
                       LoRaFrame resp;
                       resp.type = FRAME_TIMESTAMP_RESP;
                       memcpy(resp.eui64, frame.eui64, 8);  // Echo sender EUI

                       char ts_str[20];
                       get_utc_timestamp(ts_str, sizeof(ts_str));  // e.g. "20250523164000"
                   
                       // Construct response: type (1) + eui64 (8) + timestamp string (14)
                       uint8_t resp_buf[1 + 8 + 14];
                       size_t idx = 0;
                       resp_buf[idx++] = (uint8_t)resp.type;
                       memcpy(&resp_buf[idx], resp.eui64, 8); idx += 8;
                       memcpy(&resp_buf[idx], ts_str, 14); idx += 14;
                        
                       if (uart_fd < 0) {
                           LOG_ERR("UART not initialized during send!");
                           break;
                       }

                       // Send over UART
                       ssize_t sent = write(uart_fd, resp_buf, idx);
                       if (sent == (ssize_t)idx) {
                           LOG_INFO("Sent timestamp response: %s", ts_str);
                       } else {
                            LOG_ERR("Failed to send full timestamp response");
                       }
    
                       break;
                       }

                   case FRAME_TRIGGER: {
                       LOG_INFO("Trigger ID: %u", frame.payload.trigger.trigger_id);

                       int radar_idx = find_radar_index_by_eui(frame.eui64);
                       if (radar_idx < 0) {
                           char radar_id_str[24] = {0};
                           for (int i = 0; i < 8; i++) {
                               snprintf(&radar_id_str[i * 2], 3, "%02X", frame.eui64[i]);
                           }
                           LOG_DEBUG("Unknown radar ID: %s. Trigger ignored.", radar_id_str);
                           break;
                       }
                        
                       LoRaFrame *trigger_frame = (LoRaFrame *)malloc(sizeof(LoRaFrame));
                       if (!trigger_frame) {
                           LOG_ERR("Failed to allocate memory for trigger frame");
                           break;
                       }
                       memcpy(trigger_frame, &frame, sizeof(LoRaFrame));

                       pthread_t trigger_thread;
                       if (pthread_create(&trigger_thread, NULL, trigger_handler_thread, trigger_frame) != 0) {
                           LOG_ERR("Failed to create trigger handler thread");
                           free(trigger_frame);
                       } else {
                           pthread_detach(trigger_thread);
                       }

                       break;
                   }

                   case FRAME_ACK:
                       LOG_INFO("ACK Type: %u, Status Code: %u",
                           frame.payload.ack.ack_type,
                           frame.payload.ack.status_code);
                       break;

                   case FRAME_TIMESTAMP_RESP:
                       LOG_INFO("TIME_RESP Received timestamp response: %u", frame.timestamp);
                       break;

                   default:
                       LOG_DEBUG("Unknown frame type received: 0x%02X", frame.type);
                       break;
               }

           } else {
               LOG_DEBUG("Invalid or unrecognized frame received");
           }
       }

        usleep(100000); // 100ms delay
    }
    LOG_INFO("UART thread exiting");
    return NULL;
}

/*
 * uart_start: Initializes UART and starts the UART handling thread.
 *
 * Returns:
 *   0 on success,
 *  -1 on failure to initialize UART or create the thread.
 */
int uart_start() {
    LOG_INFO("Initializing UART on device: %s", UART_DEVICE);

    uart_fd = init_uart(UART_DEVICE);
    if (uart_fd < 0) {
        LOG_ERR("UART initialization failed for device: %s", UART_DEVICE);
        return -1;
    }

    LOG_INFO("UART device opened successfully");

    if (pthread_create(&uart_thread, NULL, uart_thread_func, NULL) != 0) {
        LOG_ERR("Failed to create UART thread: %s", strerror(errno));
        close(uart_fd);
        return -1;
    }

    LOG_INFO("UART thread created successfully for device: %s", UART_DEVICE);
    return 0;
}

void uart_stop() {
    LOG_INFO("Stopping UART module");
    keep_running = 0;

    if (pthread_join(uart_thread, NULL) != 0) {
        LOG_ERR("Failed to join UART thread: %s", strerror(errno));
    } else {
        LOG_INFO("UART thread joined successfully");
    }

    if (uart_fd >= 0) {
        close(uart_fd);
        uart_fd = -1;
        LOG_INFO("UART device %s closed", UART_DEVICE);
    }
}

int setup_logging() {
    // Ensure log directory exists
    if (mkdir(LOG_FOLDER_PATH, 0777) == -1) {
        if (errno != EEXIST) {
            fprintf(stderr, "Failed to create log directory: %s (errno: %d)\n", LOG_FOLDER_PATH, errno);
            return -1;
        }
    }

    // Open the log file in append mode
    log_file = fopen(LOG_FILE_PATH, "a");
    if (!log_file) {
        perror("Failed to open log file");
        return -1;
    }

    LOG_INFO("Log file opened for appending: %s", LOG_FILE_PATH);
    return 0;
}

int uart_send_reset_to_stm32() {
    const char *reset_cmd = RESET_CMD;
    int attempts = 3;

    for (int i = 0; i < attempts; i++) {
        if (uart_fd < 0) return -1;
        ssize_t ret = write(uart_fd, reset_cmd, strlen(reset_cmd));
        if (ret > 0) {
            return 0;  // Success
        }
        usleep(100000);  // 100 ms delay
    }
    return -1;  // All attempts failed
}

/*
 * Function: main
 * ----------------------------
 * Entry point for the Radar Trigger application.
 * - Parses radar and camera configuration.
 * - Sets up signal handlers for clean shutdown.
 * - Starts UART communication with radar devices.
 * - Waits for termination signal to stop UART safely.
 *
 * Returns:
 *   0 on successful execution, 1 on UART failure.
 */
int main() {

    if (setup_logging() != 0) {
        fprintf(stderr, "Failed to set up logging. Exiting.\n");
        return 1;
    }

    if (log_file) {
        setvbuf(log_file, NULL, _IONBF, 0); // no buffering
    }
    // optionally also make stdout unbuffered
    setvbuf(stdout, NULL, _IONBF, 0);
    
    LOG_INFO("Radar Trigger starting up...................!!!");
    
    // Step 1: Parse configuration
    LOG_INFO("Parsing configuration file: %s", CONFIG_FILE);
    parse_config_file(CONFIG_FILE);

    print_radar_configs();

    // Step 2: Register signal handlers
    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);
    LOG_INFO("Signal handlers registered");

    // Step 3: Start UART
    if (uart_start() < 0) {
        LOG_ERR("Failed to start UART module");
        return 1;
    }
    LOG_INFO("UART module started");

    // Step 4: Send reset command to STM32
    LOG_INFO("Sending RESET command to STM32...");
    if (uart_send_reset_to_stm32() < 0) {
        LOG_ERR("Failed to send RESET command to STM32");
        uart_stop();
        return 1;
    }
    LOG_INFO("RESET command sent to STM32");

    // Step 5: Main loop
    LOG_INFO("Entering main loop (waiting for signal)");
    while (keep_running) {
        sleep(1);  // Avoid busy looping
    }
    // Step 6: Stop UART
    LOG_INFO("Stopping UART module");
    uart_stop();

    LOG_INFO("Radar Trigger shutting down");
    if (log_file) {
     fclose(log_file);
    }

    return 0;
}

