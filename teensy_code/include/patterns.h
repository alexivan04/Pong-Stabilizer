#ifndef PATTERNS_H
#define PATTERNS_H

// Ball target patterns (main.cpp), also played by the dry run (dryRun.cpp)
enum PatternType {
    PATTERN_CENTER    = 0,
    PATTERN_CIRCLE    = 1,
    PATTERN_STAR      = 2,
    PATTERN_FIGURE8   = 3,
    PATTERN_CYCLE_ALL = 4,
    // Test-only patterns, selected by 5_test_runner.py; never part of CYCLE_ALL
    PATTERN_STEP_X    = 5,
    PATTERN_STEP_Y    = 6,
    // Bouncing the ball at the centre (bounce.cpp); never part of CYCLE_ALL
    PATTERN_BOUNCE    = 7
};

// target (mm) of pattern pt at t seconds
void getPatternTarget(PatternType pt, float t, float &tx, float &ty);

#endif
