#pragma once 
#include <iostream>
#include <fstream>
#include <string>
#include <algorithm>
#include <vector>
#include <ctime>
#include <chrono>
#include <limits>
using namespace std ;

string trim(const string& s) ;

struct TimeLimitReached {};

class TimeBudget {
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    double seconds;
public:
    explicit TimeBudget(double seconds) : seconds(seconds) {}
    void check() const {
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= seconds)
            throw TimeLimitReached{};
    }
};

class Timer {
private:
    clock_t _clock ;
public:
    Timer(){
        set_clock() ;
    }
    void set_clock(){
        _clock = clock() ; 
    }
    double get_duration_million_second() const {
        return double(clock()-_clock) * 1e3 / CLOCKS_PER_SEC  ; 
    }
    double get_duration_micro_second() const {
        return double(clock()-_clock) * 1e6 / CLOCKS_PER_SEC ; 
    }
} ;

int rand_range(const pair<int, int>& range) ; 
