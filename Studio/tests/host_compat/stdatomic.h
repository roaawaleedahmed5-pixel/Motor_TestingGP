/* Only for host tests with a compiler older than C11. Single-threaded. */
#pragma once
#include <stdbool.h>
typedef volatile bool atomic_bool;
#define atomic_load(p) (*(p))
#define atomic_store(p,v) (*(p)=(v))
