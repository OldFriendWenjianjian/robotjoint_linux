#ifndef JOINT_PHASE_MAPPING_H
#define JOINT_PHASE_MAPPING_H
#include <stdint.h>
/* Existing terminal wiring: motor V,W,U. Special build: motor U,V,W. */
#ifndef MOTOR_WIRING_UVW
#define MOTOR_WIRING_UVW 0
#endif
#if MOTOR_WIRING_UVW != 0 && MOTOR_WIRING_UVW != 1
#error "MOTOR_WIRING_UVW must be 0 or 1"
#endif
static inline void joint_phase_to_bridge(int32_t *u, int32_t *v, int32_t *w)
{
#if MOTOR_WIRING_UVW
    int32_t first=*u; *u=*w; *w=*v; *v=first;
#else
    (void)u; (void)v; (void)w;
#endif
}
static inline void joint_phase_from_bridge(int32_t *u, int32_t *v, int32_t *w)
{
#if MOTOR_WIRING_UVW
    int32_t first=*u; *u=*v; *v=*w; *w=first;
#else
    (void)u; (void)v; (void)w;
#endif
}
#endif
