// 仅用于桌面演练。按绝对时间唤醒，保留回放原始 dt，单独统计电脑调度波动。
#pragma once
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "../../src/config.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

static LARGE_INTEGER frequency;
static HANDLE timer;

static int64_t now_us(void) {
    LARGE_INTEGER t;
    if (!QueryPerformanceCounter(&t)) exit(1);
    return (int64_t)(t.QuadPart * 1e6 / frequency.QuadPart);
}

static void wait_us(int64_t us) {
    LARGE_INTEGER due;
    due.QuadPart = -10 * us;
    if (!SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE) ||
        WaitForSingleObject(timer, INFINITE) != WAIT_OBJECT_0) exit(1);
}
#else
#include <errno.h>
#include <time.h>

static int64_t now_us(void) {
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) exit(1);
    return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

static void wait_us(int64_t us) {
    struct timespec d = {us / 1000000, us % 1000000 * 1000};
    if (nanosleep(&d, NULL) && errno != EINTR) exit(1);
}
#endif

static int64_t start_us, next_us, wake_us;
static unsigned ticks, late, overruns;

static void pace_init(void) {
#ifdef _WIN32
    // 旧版 MinGW 头文件缺少高分辨率定时器声明。仅在 --live 时申请，避免忙等。
    typedef HANDLE (WINAPI *CreateTimer)(LPSECURITY_ATTRIBUTES, LPCWSTR, DWORD, DWORD);
    CreateTimer create = (CreateTimer)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "CreateWaitableTimerExW");
    if (create) timer = create(NULL, NULL, 0x02, TIMER_MODIFY_STATE | SYNCHRONIZE);
    if (!timer || !QueryPerformanceFrequency(&frequency)) {
        fputs("Live replay requires a Windows high-resolution waitable timer.\n", stderr);
        exit(1);
    }
#endif
    start_us = next_us = now_us();
}

static void pace_begin(void) {
    while ((wake_us = now_us()) < next_us) wait_us(next_us - wake_us);
    next_us += CTRL_LOOP_PERIOD_US;
    ++ticks;
}

static void pace_end(void) {
    // 首项含系统唤醒延迟，次项只看从唤醒到本次步进结束的墙钟时间。
    int64_t finish = now_us();
    if (finish > next_us) ++late;
    if (finish - wake_us >= (int64_t)CTRL_LOOP_PERIOD_US) ++overruns;
}

static void pace_report(void) {
#ifdef _WIN32
    CloseHandle(timer);
#endif
    if (ticks < 2 || wake_us <= start_us) exit(1);
    fprintf(stderr, "[HOST%s] %u ticks, %.2f Hz, late finishes=%u, steps >= %u us=%u\n",
            late || overruns ? " WARN" : "", ticks, (ticks - 1) * 1e6 / (wake_us - start_us),
            late, (unsigned)CTRL_LOOP_PERIOD_US, overruns);
}
