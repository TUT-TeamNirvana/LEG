#include <assert.h>
#include <math.h>
#include "stair_contact_estimator.h"

int main(void)
{
    assert(stair_contact_corroborated(1,1,0,0,.05f,.1f,-.1f,.02f));
    assert(!stair_contact_corroborated(1,1,1,0,.05f,.1f,-.1f,.02f));
    assert(!stair_contact_corroborated(1,1,0,1,.05f,.1f,-.1f,.02f));
    assert(!stair_contact_corroborated(1,0,0,0,.05f,.1f,-.1f,.02f));
    assert(!stair_contact_corroborated(1,1,0,0,.12f,.1f,-.1f,.02f));
    assert(!stair_contact_corroborated(1,1,0,0,.05f,.1f,-.1f,NAN));
    assert(fabsf(stair_contact_uncertainty(.043f,.020f,.010f,0)-.043f)<1e-6f);
    assert(fabsf(stair_contact_uncertainty(.043f,.020f,.010f,1)-.040f)<1e-6f);
    assert(fabsf(stair_contact_uncertainty(.031f,.020f,.010f,1)-.030f)<1e-6f);
    return 0;
}
