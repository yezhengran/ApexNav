/* Bounded, stationary URG-04LX-UG01 capture using the upstream urg_c driver.
 * Default invocation opens nothing. --capture records 50 scans to stdout.
 * No CAN, ROS, network listener, permission changes or arbitrary device path.
 */
#define _POSIX_C_SOURCE 200809L
#define _XOPEN_SOURCE 700
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <urg_c/urg_sensor.h>
#include <urg_c/urg_utils.h>

#define DEVICE "/dev/serial/by-id/usb-Hokuyo_Data_Flex_for_USB_URG-Series_USB_Driver-if00"
#define SCANS 50
static volatile sig_atomic_t interrupted = 0;
static void on_signal(int sig) { interrupted = sig; }
static double now(clockid_t clock) {
    struct timespec t;
    if (clock_gettime(clock, &t)) return -1;
    return t.tv_sec + t.tv_nsec / 1e9;
}

#ifndef URG_CAPTURE_TEST
static int usb_id(const char *parent, const char *field, const char *expected) {
    char path[PATH_MAX], value[32];
    if (snprintf(path, sizeof(path), "%s/%s", parent, field) >= (int)sizeof(path)) return 0;
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    int ok = fgets(value, sizeof(value), f) != NULL;
    fclose(f);
    if (!ok) return 0;
    value[strcspn(value, "\r\n")] = 0;
    return strcmp(value, expected) == 0;
}

static int validate_device(char resolved[PATH_MAX]) {
    struct stat info;
    if (!realpath(DEVICE, resolved) || stat(resolved, &info) || !S_ISCHR(info.st_mode)) return 0;
    const char *name = strrchr(resolved, '/');
    if (!name || strncmp(++name, "ttyACM", 6)) return 0;
    char link[PATH_MAX], parent[PATH_MAX];
    if (snprintf(link, sizeof(link), "/sys/class/tty/%s/device", name) >= (int)sizeof(link)
        || !realpath(link, parent)) return 0;
    do {
        if (usb_id(parent, "idVendor", "15d1") && usb_id(parent, "idProduct", "0000")) return 1;
        char *slash = strrchr(parent, '/');
        if (!slash) break;
        *slash = 0;
    } while (*parent);
    return 0;
}
#else
// Compiled only by the pseudo-terminal integration test, never the live build.
static int validate_device(char resolved[PATH_MAX]) {
    struct stat info;
    const char *path = getenv("URG_TEST_DEVICE");
    return path && !strncmp(path, "/dev/pts/", 9) && realpath(path, resolved)
        && !stat(resolved, &info) && S_ISCHR(info.st_mode);
}
#endif

static int verify_idle(urg_t *urg) {
    // Some urg_c versions only terminate MESM at a space/'(', and cannot parse
    // this device's plain "MESM:IDLE;". Check the bounded II reply directly.
    char line[256];
    int laser_off = 0, idle = 0;
    if (connection_write(&urg->connection, "II\n", 3) != 3) return 0;
    for (int row = 0; row < 16; ++row) {
        int n = connection_readline(&urg->connection, line, sizeof(line), 500);
        if (n < 0) return 0;
        if (row == 0) { if (strcmp(line, "II")) return 0; continue; }
        if (row == 1) { if (strcmp(line, "00P")) return 0; continue; }
        if (n == 0) return laser_off && idle;
        if (n < 3 || line[n-2] != ';') return 0;
        unsigned sum = 0;
        for (int i = 0; i < n-2; ++i) {
            if (line[i] < 32 || line[i] > 126) return 0;
            sum += (unsigned char)line[i];
        }
        if (line[n-1] != (char)((sum & 63)+48)) return 0;
        line[n-2] = 0;
        if (!strcmp(line, "LASR:OFF")) laser_off = 1;
        if (!strcmp(line, "MESM:IDLE")) idle = 1;
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 1) {
        puts("{\"mode\":\"offline-plan\",\"opens_device\":false,\"starts_motion\":false,"
             "\"capture_scans\":50,\"expected_scan_seconds\":5,"
             "\"soft_wall_limit_seconds\":15,\"external_timeout_required\":true}");
        return 0;
    }
    if (argc != 2 || (strcmp(argv[1], "--capture") && strcmp(argv[1], "--capture-revolution") && strcmp(argv[1], "--capture-navigation"))) {
        fputs("Usage: urg_capture [--capture|--capture-revolution|--capture-navigation]\n", stderr);
        return 2;
    }
    /* SCIP's two-digit count cannot encode 600. Stream mode is bounded here
     * by count, wall time, alarm AND the caller's external timeout. */
    const int revolution = !strcmp(argv[1], "--capture-revolution");
    const int navigation = !strcmp(argv[1], "--capture-navigation");
    const int scan_count = navigation ? 9000 : revolution ? 600 : SCANS;
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct sigaction action = {0};
    action.sa_handler = on_signal;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);
    sigaction(SIGALRM, &action, NULL);
    sigaction(SIGPIPE, &action, NULL);
    alarm(navigation ? 910 : revolution ? 70 : 15);
    double started = now(CLOCK_MONOTONIC);
    const char *error = NULL;
    int lockfd = -1, opened = 0, have_settings = 0, exclusive = 0, captured = 0;
    int stop_ok = 0, idle = 0;
    char device[PATH_MAX];
    struct termios saved;
    urg_t urg = {0};
    long ranges[2048];
    if (!validate_device(device)) { error = "USB identity validation failed"; goto finish; }
    lockfd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (lockfd < 0) { error = "Cannot open USB serial device"; goto finish; }
    if (flock(lockfd, LOCK_EX | LOCK_NB) || tcgetattr(lockfd, &saved)) {
        error = "Device busy or serial settings unavailable"; goto finish;
    }
    have_settings = 1;
    if (urg_open(&urg, URG_SERIAL, device, 115200) < 0 || !urg.is_active) {
        error = "Upstream URG driver initialization failed"; goto finish;
    }
    opened = 1;
    urg_set_timeout_msec(&urg, 500);
    if (ioctl(lockfd, TIOCEXCL)) { error = "Cannot claim serial device exclusively"; goto finish; }
    exclusive = 1;
    const char *model = urg_sensor_product_type(&urg);
    if (!model || !strstr(model, "URG-04LX-UG01")) { error = "Unexpected laser model"; goto finish; }
    int first, last;
    long low, high;
    urg_step_min_max(&urg, &first, &last);
    urg_distance_min_max(&urg, &low, &high);
    if (first != -340 || last != 341 || low != 20 || high != 5600
        || urg.area_resolution != 1024 || urg_scan_usec(&urg) != 100000
        || urg_max_data_size(&urg) > 2048) {
        error = "Parameters differ from identified sensor"; goto finish;
    }
    if (urg_set_scanning_parameter(&urg, first, last, 1) < 0 || interrupted) {
        error = "Scan setup failed or cancelled"; goto finish;
    }
    printf("{\"type\":\"metadata\",\"model\":\"URG-04LX-UG01\","
           "\"frame\":\"laser_unaligned\",\"angle_min_rad\":%.12f,\"angle_increment_rad\":%.12f,"
           "\"count\":682,\"scan_period_s\":0.1,\"range_min_m\":0.02,\"range_max_m\":5.6,"
           "\"starts_motion\":false,\"time_is_synchronized\":false}\n",
           urg_step2rad(&urg, first), urg_step2rad(&urg, 1));
    if (urg_start_measurement(&urg, URG_DISTANCE, (revolution || navigation) ? 0 : SCANS, 0) < 0) {
        error = "Scan start failed"; goto finish;
    }
    long previous = -1;
    for (int i = 0; i < scan_count && !interrupted; ++i) {
        if (now(CLOCK_MONOTONIC) - started > (navigation ? 907 : revolution ? 67 : 12)) { error = "Capture time limit reached"; break; }
        long sensor_ms = -1;
        unsigned long long sdk_stamp = 0;
        double before = now(CLOCK_MONOTONIC);
        int n = urg_get_distance(&urg, ranges, &sensor_ms, &sdk_stamp);
        double after = now(CLOCK_MONOTONIC), wall = now(CLOCK_REALTIME);
        if (n != last-first+1 || sensor_ms < 0 || sensor_ms >= (1L<<24)) {
            error = "Invalid or missing scan"; break;
        }
        // Device time wraps after 2^24 milliseconds; keep the raw tick as evidence.
        long delta = previous < 0 ? 100 : (sensor_ms-previous+(1L<<24)) % (1L<<24);
        if (delta < 50 || delta > 250) { error = "Repeated or discontinuous sensor time"; break; }
        previous = sensor_ms;
        int valid = 1;
        for (int j = 0; j < n; ++j) if (ranges[j] < 0 || ranges[j] > 262143) valid = 0;
        if (!valid) { error = "Invalid range encoding"; break; }
        printf("{\"type\":\"scan\",\"index\":%d,\"sensor_ms\":%ld,"
               "\"receive_wall_s\":%.9f,\"receive_monotonic_s\":%.9f,"
               "\"read_duration_s\":%.6f,\"ranges_mm\":[", i, sensor_ms, wall, after, after-before);
        for (int j = 0; j < n; ++j) printf("%s%ld", j ? "," : "", ranges[j]);
        puts("]}");
        captured++;
        if (ferror(stdout)) { error = "Output stream failed"; break; }
    }
finish:
    if (opened) {
        stop_ok = urg_stop_measurement(&urg) == 0;
        idle = stop_ok && verify_idle(&urg);
        urg_close(&urg);
        if (!error && (!stop_ok || !idle)) error = "Laser off / idle verification failed";
    }
    if (lockfd >= 0) {
        if (exclusive && ioctl(lockfd, TIOCNXCL)) error = "Cannot release exclusive serial claim";
        if (have_settings && tcsetattr(lockfd, TCSANOW, &saved)) error = "Cannot restore serial settings";
        close(lockfd);
    }
    alarm(0);
    int ok = !error && !interrupted && captured == scan_count && stop_ok && idle;
    printf("{\"type\":\"summary\",\"completed\":%s,\"scans\":%d,"
           "\"stop_acknowledged\":%s,\"sensor_idle\":%s,\"signal\":%d,\"starts_motion\":false,",
           ok ? "true" : "false", captured, stop_ok ? "true" : "false", idle ? "true" : "false", interrupted);
    if (error) printf("\"error\":\"%s\"}\n", error);
    else puts("\"error\":null}");
    return ok ? 0 : 1;
}
