#pragma once

// robot-copy builds Robot One (the reference project defaults to Robot Two).
#ifndef ACTIVE_ROBOT
#define ACTIVE_ROBOT 1
#endif

#if ACTIVE_ROBOT != 1 && ACTIVE_ROBOT != 2
#error "ACTIVE_ROBOT must be 1 or 2"
#endif
