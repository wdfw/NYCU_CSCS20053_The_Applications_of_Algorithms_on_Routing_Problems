#pragma once
#include <iostream>
#include <chrono> 
#include <ctime> 

#include <chrono>

class Timer {
public:
    Timer() : start_node(std::chrono::high_resolution_clock::now()) {}

    bool reset() {
        start_node = std::chrono::high_resolution_clock::now();
        return true ; 
    }

    // 新增：取得微秒 (us)
    long long elapsed_us() const {
        auto now = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(now - start_node).count();
    }

    // 取得毫秒 (ms)
    long long elapsed_ms() const {
        auto now = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(now - start_node).count();
    }

    double elapsed_sec() const {
        // 直接從微秒換算成秒，精確度更高
        return static_cast<double>(elapsed_us()) / 1000000.0;
    }

private:
    std::chrono::time_point<std::chrono::high_resolution_clock> start_node;
};