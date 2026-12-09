/*
 * HX711의 짧은 GPIO 처리 구간을 Python 밖에서 한 번에 실행합니다.
 *
 * 핀 설정과 핀 사용 권한은 Jetson.GPIO가 담당합니다. 여기서는 이미 열린
 * GPIO line handle을 받아 Linux GPIO ioctl로 읽고 씁니다. 물리 메모리의
 * GPIO 레지스터를 직접 수정하거나, pinmux/실시간 우선순위를 바꾸지 않습니다.
 *
 * 25개 펄스 동안 핀 번호 조회, Python 함수 호출, 전달 구조체의 반복 생성을
 * 없앱니다. HIGH 구간은 시작 명령 전부터 LOW 명령 반환 뒤까지 측정하며,
 * 50 us 초과 시 값을 버리고 LOW 복구를 시도합니다. 이 측정은 물리 펄스 폭의
 * 상한 추정입니다. 일반 Linux에서 스케줄링 지연이 없어지는 것은 아닙니다.
 *
 * 빌드: python support/read_loadcell.py --build-native
 * C 라이브러리는 빌드한 CPU용입니다. Jetson에서 직접 빌드해야 합니다.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <linux/gpio.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>

enum {
    HX_OK = 0, HX_READY_TIMEOUT = 1, HX_HIGH_TIMEOUT = 2,
    HX_NEXT_NOT_HIGH = 3, HX_SATURATED = 4, HX_IO_ERROR = 5,
    HX_CLOCK_ERROR = 6, HX_BAD_ARGUMENT = 7
};

/* ctypes 쪽에서도 같은 고정 폭 정수/순서를 사용하고 크기를 확인합니다. */
struct hx711_result {
    int32_t raw_counts;
    int32_t system_errno;
    uint64_t high_upper_ns;
    uint64_t frame_ns;
    uint32_t pulses;
    uint32_t low_restored;
};

uint32_t hx711_native_abi(void) { return 1; }
uint32_t hx711_native_result_size(void) {
    return (uint32_t)sizeof(struct hx711_result);
}

static int now_ns(uint64_t *value) {
    struct timespec current;
    if (clock_gettime(CLOCK_MONOTONIC, &current) != 0) return -1;
    *value = (uint64_t)current.tv_sec * UINT64_C(1000000000)
           + (uint64_t)current.tv_nsec;
    return 0;
}

static int read_level(int fd, struct gpiohandle_data *data) {
    if (ioctl(fd, GPIOHANDLE_GET_LINE_VALUES_IOCTL, data) != 0) return -1;
    return data->values[0] != 0;
}

static int write_level(int fd, struct gpiohandle_data *data) {
    return ioctl(fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, data);
}

/* HIGH/LOW 최소 유지 시간. HIGH 중에는 sleep/메모리 할당을 하지 않습니다. */
static int hold_since(uint64_t start, uint64_t duration) {
    uint64_t current;
    do {
        if (now_ns(&current) != 0) return -1;
    } while (current - start < duration);
    return 0;
}

/* 모든 정상/오류 종료에서 LOW를 다시 요청합니다. 성공 여부도 돌려줍니다. */
static int finish(int sck_fd, struct hx711_result *result, int status,
                  int saved_errno, int frame_started, uint64_t frame_start) {
    struct gpiohandle_data low = {{0}};
    uint64_t end;
    if (write_level(sck_fd, &low) == 0) {
        result->low_restored = 1;
    } else {
        if (saved_errno == 0) saved_errno = errno;
        if (status == HX_OK) status = HX_IO_ERROR;
    }
    if (frame_started) {
        if (now_ns(&end) == 0) {
            result->frame_ns = end - frame_start;
        } else if (status == HX_OK) {
            status = HX_CLOCK_ERROR;
            saved_errno = errno;
        }
    }
    result->system_errno = saved_errno;
    return status;
}

/*
 * 이전 프로세스가 읽기 도중 멈췄어도 첫 프레임의 시작을 맞춥니다.
 * 이 HIGH는 일반 읽기 펄스가 아니라 의도한 전원 차단/리셋 동작입니다.
 */
int hx711_native_reset(int sck_fd, struct hx711_result *result) {
    struct gpiohandle_data low = {{0}}, high = {{1}};
    const struct timespec reset_hold = {0, 1000000};
    const struct timespec settle = {0, 500000000};
    if (result == NULL) return HX_BAD_ARGUMENT;
    memset(result, 0, sizeof(*result));
    if (sck_fd < 0) {
        result->system_errno = EINVAL;
        return HX_BAD_ARGUMENT;
    }
    if (write_level(sck_fd, &low) != 0 || write_level(sck_fd, &high) != 0)
        return finish(sck_fd, result, HX_IO_ERROR, errno, 0, 0);
    if (nanosleep(&reset_hold, NULL) != 0)
        return finish(sck_fd, result, HX_IO_ERROR, errno, 0, 0);
    if (write_level(sck_fd, &low) != 0)
        return finish(sck_fd, result, HX_IO_ERROR, errno, 0, 0);
    /* RATE=10의 전원 투입 후 안정 시간 400 ms에 여유를 둡니다. */
    if (nanosleep(&settle, NULL) != 0)
        return finish(sck_fd, result, HX_IO_ERROR, errno, 0, 0);
    return finish(sck_fd, result, HX_OK, 0, 0, 0);
}

int hx711_native_read(int dout_fd, int sck_fd, uint64_t timeout_ns,
                     uint64_t max_high_ns, struct hx711_result *result) {
    /* 전달 구조체는 루프 밖에서 한 번만 준비합니다. 핀은 각각 한 개입니다. */
    struct gpiohandle_data low = {{0}}, high = {{1}}, data = {{0}};
    const struct timespec poll_wait = {0, 1000000};
    uint64_t start, current, frame_start = 0;
    uint64_t begin, raised, lowered, width;
    uint32_t raw = 0;
    int level, status, saved_errno, frame_started = 0;
    if (result == NULL) return HX_BAD_ARGUMENT;
    memset(result, 0, sizeof(*result));
    if (dout_fd < 0 || sck_fd < 0 || dout_fd == sck_fd || timeout_ns == 0 ||
        max_high_ns == 0 || max_high_ns > 50000) {
        result->system_errno = EINVAL;
        return HX_BAD_ARGUMENT;
    }
    if (write_level(sck_fd, &low) != 0) {
        status = HX_IO_ERROR; saved_errno = errno; goto done;
    }
    if (now_ns(&start) != 0) {
        status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
    }
    /* 새 변환이 준비될 때까지는 SCK를 LOW로 두고 기다립니다. */
    for (;;) {
        level = read_level(dout_fd, &data);
        if (level < 0) { status = HX_IO_ERROR; saved_errno = errno; goto done; }
        if (level == 0) break;
        if (now_ns(&current) != 0) {
            status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
        }
        if (current - start >= timeout_ns) {
            status = HX_READY_TIMEOUT; saved_errno = 0; goto done;
        }
        if (nanosleep(&poll_wait, NULL) != 0) {
            status = HX_IO_ERROR; saved_errno = errno; goto done;
        }
    }
    if (now_ns(&frame_start) != 0) {
        status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
    }
    frame_started = 1;
    for (unsigned int pulse = 0; pulse < 25; ++pulse) {
        if (now_ns(&begin) != 0) {
            status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
        }
        if (write_level(sck_fd, &high) != 0) {
            status = HX_IO_ERROR; saved_errno = errno; goto done;
        }
        ++result->pulses;
        /* HIGH 명령 반환 뒤에도 최소 1 us를 유지합니다. */
        if (now_ns(&raised) != 0 || hold_since(raised, 1000) != 0) {
            status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
        }
        if (write_level(sck_fd, &low) != 0) {
            status = HX_IO_ERROR; saved_errno = errno; goto done;
        }
        if (now_ns(&lowered) != 0) {
            status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
        }
        width = lowered - begin;
        if (width > result->high_upper_ns) result->high_upper_ns = width;
        if (width > max_high_ns) {
            status = HX_HIGH_TIMEOUT; saved_errno = 0; goto done;
        }
        /* 데이터 읽기, 정수 계산, 다음 준비는 모두 LOW 동안 처리합니다. */
        if (pulse < 24) {
            level = read_level(dout_fd, &data);
            if (level < 0) { status = HX_IO_ERROR; saved_errno = errno; goto done; }
            raw = (raw << 1) | (uint32_t)level;
        }
        if (hold_since(lowered, 1000) != 0) {
            status = HX_CLOCK_ERROR; saved_errno = errno; goto done;
        }
    }
    level = read_level(dout_fd, &data);
    if (level < 0) { status = HX_IO_ERROR; saved_errno = errno; goto done; }
    if (level == 0) { status = HX_NEXT_NOT_HIGH; saved_errno = 0; goto done; }
    result->raw_counts = (int32_t)((raw & 0x800000)
        ? (int64_t)raw - INT64_C(16777216) : (int64_t)raw);
    status = (raw == 0x800000 || raw == 0x7fffff) ? HX_SATURATED : HX_OK;
    saved_errno = 0;
done:
    return finish(sck_fd, result, status, saved_errno, frame_started, frame_start);
}

#ifdef HX711_SELF_TEST
/*
 * 자동 시험 전용 진입점입니다. 일반 .so 빌드에는 이 부분이 들어가지 않습니다.
 * 링커의 --wrap으로 GPIO/시계/대기 함수를 가짜로 연결하므로 실제 핀에 접근하지
 * 않고, 위의 실제 C 수집 함수를 그대로 호출해 정상/오류 경로를 확인합니다.
 */
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

static const char *test_mode;
static uint64_t test_now, test_begin, test_last_clock, test_forced_width;
static uint64_t test_read_cost, test_slept;
static uint32_t test_raw = 0x123456, test_pulses, test_phase_errors, test_ready_polls;
static int test_level, test_failed_once;

/* ctypes로 실제 Python/C 연결까지 시험할 때도 같은 가짜 장치를 초기화합니다. */
void hx711_native_test_mode(const char *mode) {
    static char mode_buffer[64];
    if (mode == NULL) mode = "normal";
    strncpy(mode_buffer, mode, sizeof(mode_buffer) - 1);
    mode_buffer[sizeof(mode_buffer) - 1] = '\0';
    test_mode = mode_buffer;
    test_now = test_begin = test_last_clock = test_forced_width = 0;
    test_read_cost = test_slept = 0;
    test_raw = 0x123456;
    test_pulses = test_phase_errors = test_ready_polls = 0;
    test_level = test_failed_once = 0;
    if (strcmp(test_mode, "negative") == 0) test_raw = 0xffffff;
    if (strcmp(test_mode, "zero") == 0) test_raw = 0;
    if (strcmp(test_mode, "positive_saturation") == 0) test_raw = 0x7fffff;
    if (strcmp(test_mode, "negative_saturation") == 0) test_raw = 0x800000;
    if (strcmp(test_mode, "slow_read") == 0) test_read_cost = 200000;
    if (strcmp(test_mode, "width_49999") == 0) test_forced_width = 49999;
    if (strcmp(test_mode, "width_50000") == 0) test_forced_width = 50000;
    if (strcmp(test_mode, "width_51400") == 0) test_forced_width = 51400;
    if (strcmp(test_mode, "width_90800") == 0) test_forced_width = 90800;
}

int __wrap_clock_gettime(clockid_t clock_id, struct timespec *current) {
    (void)clock_id;
    if (strcmp(test_mode, "clock_error") == 0 && test_level && !test_failed_once) {
        test_failed_once = 1; errno = EIO; return -1;
    }
    test_last_clock = test_now;
    current->tv_sec = (time_t)(test_now / UINT64_C(1000000000));
    current->tv_nsec = (long)(test_now % UINT64_C(1000000000));
    test_now += 100;
    return 0;
}

int __wrap_nanosleep(const struct timespec *request, struct timespec *remaining) {
    (void)remaining;
    if (strcmp(test_mode, "reset_interrupted") == 0 && test_level) {
        errno = EINTR; return -1;
    }
    uint64_t duration = (uint64_t)request->tv_sec * UINT64_C(1000000000)
                      + (uint64_t)request->tv_nsec;
    test_now += duration;
    test_slept += duration;
    return 0;
}

int __wrap_ioctl(int fd, unsigned long request, ...) {
    va_list arguments;
    va_start(arguments, request);
    struct gpiohandle_data *data = va_arg(arguments, struct gpiohandle_data *);
    va_end(arguments);
    if (fd == 11 && request == GPIOHANDLE_SET_LINE_VALUES_IOCTL) {
        int next = data->values[0] != 0;
        if (!next && test_level &&
            ((strcmp(test_mode, "low_error_once") == 0 && !test_failed_once) ||
             strcmp(test_mode, "low_error_always") == 0)) {
            test_failed_once = 1; errno = EIO; return -1;
        }
        if (next && !test_level) {
            ++test_pulses;
            test_begin = test_last_clock;
        }
        test_now += 1000;
        if (!next && test_level && test_forced_width)
            test_now = test_begin + test_forced_width;
        test_level = next;
        if (next && strcmp(test_mode, "high_error") == 0) {
            /* 오류를 반환했어도 핀이 이미 HIGH가 됐을 수 있는 상황입니다. */
            errno = EIO; return -1;
        }
        return 0;
    }
    if (fd == 10 && request == GPIOHANDLE_GET_LINE_VALUES_IOCTL) {
        test_now += test_read_cost;
        if (test_level) ++test_phase_errors;
        if (strcmp(test_mode, "read_error") == 0 && test_pulses) {
            errno = EIO; return -1;
        }
        if (strcmp(test_mode, "ready_timeout") == 0) {
            data->values[0] = 1;
        } else if (strcmp(test_mode, "stuck_low") == 0) {
            data->values[0] = 0;
        } else if (!test_pulses) {
            data->values[0] = strcmp(test_mode, "ready_later") == 0 && test_ready_polls++ < 3;
        } else if (test_pulses <= 24) {
            data->values[0] = (test_raw >> (24 - test_pulses)) & 1;
        } else {
            data->values[0] = 1;
        }
        return 0;
    }
    errno = EBADF;
    return -1;
}

int main(int argc, char **argv) {
    struct hx711_result result;
    uint64_t limit = 50000;
    int status;
    if (argc != 2) return 2;
    hx711_native_test_mode(argv[1]);
    if (strcmp(test_mode, "bad_limit") == 0) limit = 55000;
    if (strcmp(test_mode, "reset") == 0 || strcmp(test_mode, "reset_interrupted") == 0) {
        status = hx711_native_reset(11, &result);
    } else {
        int dout_fd = strcmp(test_mode, "bad_fd") == 0 ? -1 : 10;
        status = hx711_native_read(dout_fd, 11, 500000000, limit, &result);
    }
    printf("{\"status\":%d,\"raw\":%" PRId32 ",\"peak_ns\":%" PRIu64
           ",\"pulses\":%" PRIu32 ",\"low_restored\":%" PRIu32
           ",\"pin_level\":%d,\"phase_errors\":%" PRIu32
           ",\"errno\":%" PRId32 ",\"sleep_ns\":%" PRIu64
           ",\"abi\":%" PRIu32 ",\"result_size\":%" PRIu32 "}\n",
           status, result.raw_counts, result.high_upper_ns, result.pulses,
           result.low_restored, test_level, test_phase_errors, result.system_errno,
           test_slept, hx711_native_abi(), hx711_native_result_size());
    return 0;
}
#endif
