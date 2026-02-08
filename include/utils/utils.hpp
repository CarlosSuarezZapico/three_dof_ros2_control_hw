#ifndef _UTILS_
#define _UTILS_

#include <cassert>
#include <cmath>
#include <iostream>

namespace general_utils{
    
    template <typename T> T VAL_SAT( T value, T maxValue, T minValue) {
        // Check for invalid min/max range
        if (minValue > maxValue) {
            assert(minValue <= maxValue && "VAL_SAT error: minValue > maxValue!");
            // Optionally swap in release mode
            T temp = minValue;
            minValue = maxValue;
            maxValue = temp;
        }
        //! SAFETY CRITICAL STEP: NANs ARE VERY DANGEROUS
        // Check for NaN (Not a Number) 
        if (std::isnan(value)) {
            // Log, throw, or fallback to safe value
            // For robots, returning 0 or minValue might be safest
            return static_cast<T>(0);  // or choose a safe default like minValue
        }
            if (value >= maxValue){
                return maxValue;
            }
            else if (value <= minValue){
                return minValue;
            }
            else{
                return value;
            }
    }

    template <typename T> T signedMinAngleBetween_0_360(T a1, T a2) {
        // Normalize to [0, 360)
        a1 = fmod(fmod(a1, 360.0) + 360.0, 360.0);
        a2 = fmod(fmod(a2, 360.0) + 360.0, 360.0);
        // Compute difference
        T diff = a2 - a1;
        // Wrap to [-180, 180]
        if (diff > 180.0) diff -= 360.0;
        if (diff < -180.0) diff += 360.0;
        return diff;
    }

    template <typename T> T signedMinAngleBetween_0_2pi(T a1, T a2){
        constexpr T two_pi = T(2) * M_PI;
        constexpr T pi     = T(M_PI);
        // Normalize to [0, 2π)
        a1 = std::fmod(std::fmod(a1, two_pi) + two_pi, two_pi);
        a2 = std::fmod(std::fmod(a2, two_pi) + two_pi, two_pi);
        // Compute difference
        T diff = a2 - a1;
        // Wrap to [-π, π]
        if (diff > pi)  diff -= two_pi;
        if (diff < -pi) diff += two_pi;
        return diff;
    }

    // Wrap angle to [0, 2*pi)
    template <typename T> T  wrapTo2Pi(T a) {
        constexpr T TWO_PI = T(2) * M_PI;
        a = std::fmod(a, TWO_PI);
        if (a < 0.0) a += TWO_PI;
        // Optional: guard against returning exactly 2*pi due to floating error
        if (a >= TWO_PI) a -= TWO_PI;
        return a;
    }

    inline void clean_terminal_screen(){
        std::cout << "\033[2J\033[H";
    }
}

#endif 
