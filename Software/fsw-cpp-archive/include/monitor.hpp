#pragma once
#include <cstdint>
#include <Arduino.h>

struct Monitor
{
    int64_t dt = 0;
    int64_t exec = 0;
    int64_t iterations = 0;
    int64_t start_time = 0;
    int64_t total_time = 0;
    int64_t dt_total = 0; // running total of dt
    int64_t largest_dt = 0;
    int64_t largest_iteration = 0;
    int64_t largest_exec = 0;
    int64_t overrun_counter = 0;
    int64_t period = 2000; // period, 2000 us
    
    inline void start()
    {   
        if (start_time == 0) {
            start_time = esp_timer_get_time();
        }
        else {
            dt = (esp_timer_get_time() - start_time);
            if (dt > largest_dt) {
                largest_dt = dt;
            }
            start_time = esp_timer_get_time();
        }
    }

    inline void stop()
    {
        exec = esp_timer_get_time() - start_time;
        total_time += exec;
        dt_total += dt;
        iterations++;
        if ((exec) > largest_exec) {
            largest_exec = exec;
            largest_iteration = iterations;
        }
        if (exec > period) {
            overrun_counter = overrun_counter + 1;
        }
    }

    inline void reset()
    {
        total_time = 0;
        iterations = 0;
        dt = 0;
        dt_total = 0;
        largest_exec = 0;
        largest_iteration = 0;
        overrun_counter = 0;
        largest_dt = 0;
    }
    
    inline float get_avg_ms()
    {
        if (iterations == 0) {
            return 0.0f;
        }
        else {
            return (float)total_time / (iterations);
        }
    }
};