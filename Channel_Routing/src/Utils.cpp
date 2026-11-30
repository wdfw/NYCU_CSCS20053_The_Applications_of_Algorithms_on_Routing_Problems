#include "Utils.hpp"


string trim(const string& s) {
    size_t first = s.find_first_not_of(" \t\r\n");
    if (string::npos == first) return "";
    size_t last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, (last - first + 1));
}


int rand_range(const pair<int, int>& range) {
    return rand()%(range.second-range.first) + range.first ; 
}

