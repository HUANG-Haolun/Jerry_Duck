#define main board_diagnostic_main
#include "icm42688_test.c"
#undef main

#include <pthread.h>
#include <time.h>

static pthread_mutex_t icm_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_t poll_tid;
static int poll_active = 0;

static double win_sum[6];
static int win_count = 0;
static int16_t last_raw[6];
static int has_last = 0;
static int icm_err = 0;

static long long mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void *icm_poll_loop(void *arg) {
    (void)arg;
    long long last_accept_ns = mono_ns();
    int err_streak = 0;

    while (1) {
        int16_t cur[6];
        int16_t temp;
        int stop_now = 0;

        pthread_mutex_lock(&icm_mtx);
        if (!poll_active || spi_fd < 0) {
            stop_now = 1;
        } else if (icm_read_sensor(cur, cur + 1, cur + 2, cur + 3, cur + 4, cur + 5, &temp) < 0) {
            if (++err_streak >= 5) {
                icm_err = -1;
            }
        } else {
            long long now = mono_ns();
            err_streak = 0;
            icm_err = 0;
            if (!has_last || memcmp(last_raw, cur, sizeof(cur)) != 0 ||
                (now - last_accept_ns) >= 5200000LL) {
                memcpy(last_raw, cur, sizeof(cur));
                has_last = 1;
                last_accept_ns = now;
                for (int j = 0; j < 6; ++j) {
                    win_sum[j] += (double)cur[j];
                }
                win_count += 1;
            }
        }
        pthread_mutex_unlock(&icm_mtx);

        if (stop_now) {
            break;
        }
        usleep(1200);
    }
    return NULL;
}

__attribute__((destructor))
void close_icm(void) {
    pthread_t tid;
    int join_needed = 0;

    pthread_mutex_lock(&icm_mtx);
    if (poll_active) {
        poll_active = 0;
        tid = poll_tid;
        join_needed = 1;
    }
    pthread_mutex_unlock(&icm_mtx);

    if (join_needed) {
        pthread_join(tid, NULL);
    }

    pthread_mutex_lock(&icm_mtx);
    if (spi_fd >= 0) {
        close(spi_fd);
        spi_fd = -1;
    }
    has_last = 0;
    win_count = 0;
    memset(win_sum, 0, sizeof(win_sum));
    pthread_mutex_unlock(&icm_mtx);
}

int open_icm(void) {
    close_icm();

    pthread_mutex_lock(&icm_mtx);
    if (spi_init() < 0 || icm_check_id() < 0 || icm_reset() < 0 ||
        icm_check_id() < 0 || icm_config() < 0) {
        if (spi_fd >= 0) {
            close(spi_fd);
            spi_fd = -1;
        }
        pthread_mutex_unlock(&icm_mtx);
        return -1;
    }
    uint8_t accel = 0, gyro = 0;
    if (icm_read_reg(REG_ACCEL_CONFIG0, &accel) < 0 ||
        icm_read_reg(REG_GYRO_CONFIG0, &gyro) < 0 ||
        accel != 0x27 || gyro != 0x27) {
        close(spi_fd);
        spi_fd = -1;
        pthread_mutex_unlock(&icm_mtx);
        return -1;
    }

    int16_t temp = 0;
    memset(win_sum, 0, sizeof(win_sum));
    win_count = 0;
    icm_err = 0;
    if (icm_read_sensor(last_raw, last_raw + 1, last_raw + 2,
                        last_raw + 3, last_raw + 4, last_raw + 5, &temp) == 0) {
        has_last = 1;
        for (int j = 0; j < 6; ++j) {
            win_sum[j] = (double)last_raw[j];
        }
        win_count = 1;
    } else {
        has_last = 0;
    }

    poll_active = 1;
    if (pthread_create(&poll_tid, NULL, icm_poll_loop, NULL) != 0) {
        poll_active = 0;
        close(spi_fd);
        spi_fd = -1;
        pthread_mutex_unlock(&icm_mtx);
        return -1;
    }
    pthread_mutex_unlock(&icm_mtx);
    return 0;
}

int sample_icm(int16_t *data) {
    int16_t temp;
    int rc;
    pthread_mutex_lock(&icm_mtx);
    rc = icm_read_sensor(data, data + 1, data + 2, data + 3, data + 4, data + 5, &temp);
    if (rc == 0) {
        memcpy(last_raw, data, sizeof(last_raw));
        has_last = 1;
    }
    pthread_mutex_unlock(&icm_mtx);
    return rc;
}

int sample_icm_window(double *mean6, int *out_count) {
    int rc = 0;
    pthread_mutex_lock(&icm_mtx);
    if (icm_err < 0) {
        rc = -1;
    } else if (win_count > 0) {
        double inv = 1.0 / (double)win_count;
        for (int j = 0; j < 6; ++j) {
            mean6[j] = win_sum[j] * inv;
            win_sum[j] = 0.0;
        }
        if (out_count) {
            *out_count = win_count;
        }
        win_count = 0;
    } else if (has_last) {
        for (int j = 0; j < 6; ++j) {
            mean6[j] = (double)last_raw[j];
        }
        if (out_count) {
            *out_count = 0;
        }
    } else {
        int16_t temp;
        rc = icm_read_sensor(last_raw, last_raw + 1, last_raw + 2,
                             last_raw + 3, last_raw + 4, last_raw + 5, &temp);
        if (rc == 0) {
            has_last = 1;
            for (int j = 0; j < 6; ++j) {
                mean6[j] = (double)last_raw[j];
            }
            if (out_count) {
                *out_count = 1;
            }
        }
    }
    pthread_mutex_unlock(&icm_mtx);
    return rc;
}
