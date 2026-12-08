/* WHY: Compiled in a separate TU from h3_spm_core.c because vertex.c and algos.c both define static DIRECTIONS. */
#include <math.h>
#pragma GCC visibility push(hidden)
#include "vertex.c"
#pragma GCC visibility pop
