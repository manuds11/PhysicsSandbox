#pragma once

#include <cstdint>
#include <chrono>

// -----------------------------------------------------------------------------
// Timing statistics
// -----------------------------------------------------------------------------

struct FTimingStats
{
    std::uint64_t Count = 0;

    double Last = 0.0;
    double Total = 0.0;
    double Min = 0.0;
    double Max = 0.0;

    double Average() const
    {
        return Count > 0 ? Total / Count : 0.0;
    }

    void Record(double Elapsed)
    {
        Last = Elapsed;
        Total += Elapsed;

        if (Count == 0 || Elapsed < Min)
        {
            Min = Elapsed;
        }

        if (Elapsed > Max)
        {
            Max = Elapsed;
        }

        ++Count;
    }

    void Reset()
    {
        *this = {};
    }
};


// -----------------------------------------------------------------------------
// Scoped timer
// -----------------------------------------------------------------------------

class FScopedTimer
{
public:

    explicit FScopedTimer(FTimingStats& InDataStruct)
        : Stats(InDataStruct)
        , Start(std::chrono::steady_clock::now())
    {
    }

    ~FScopedTimer()
    {
        const auto End = std::chrono::steady_clock::now();

        const double Elapsed =
            std::chrono::duration<double>(End - Start).count();

        Stats.Record(Elapsed);
    }

    FScopedTimer(const FScopedTimer&) = delete;
    FScopedTimer& operator=(const FScopedTimer&) = delete;

private:

    FTimingStats& Stats;
    std::chrono::steady_clock::time_point Start;
};