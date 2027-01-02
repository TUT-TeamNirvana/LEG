#include <assert.h>
#include <math.h>
#include "stair_support_gate.h"

int main(void)
{
    /* First recovered SUPPORT frame from 2027-01-02. */
    assert(stair_support_ready(1,.061f,.039f,.007f));
    /* A previous confirmation cannot substitute for current transfer. */
    assert(!stair_support_ready(0,.061f,.039f,.007f));
    assert(!stair_support_ready(1,.042f,.039f,.007f));
    assert(!stair_support_ready(1,.061f,.039f,.035f));
    assert(!stair_support_ready(1,.061f,NAN,.007f));
    return 0;
}
