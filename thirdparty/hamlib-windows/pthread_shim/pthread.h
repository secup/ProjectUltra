#pragma once

// Hamlib's headers name two winpthreads types that MSVC has no header for. They are declared here
// at winpthreads' sizes, both one pointer wide, for the compiler alone: our code calls Hamlib's
// functions and never reads one of its structures.

#include <stdint.h>

typedef uintptr_t pthread_t;
typedef intptr_t pthread_mutex_t;
