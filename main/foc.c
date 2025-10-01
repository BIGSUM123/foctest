#include "foc.h"
#include <float.h>
#include <math.h>

/**
 * @brief clrake变换
 * alpha = u - (v + w)sin(30°) * (2 / 3). (2 / 3)为等幅值变换系数
 * beta = (v - w)cos(30°) * (2 / 3).
 *
 * @param uvw
 * 
 * @param uvw 
 * @param ab 
 */
void foc_clrake_transform(foc_uvw_coord_t *uvw, foc_ab_coord_t *ab)
{
    ab->alpha = uvw->u - (uvw->v + uvw->w) * 1 / 3.0f; 
    ab->beta = (uvw->v - uvw->w) * sqrt(3) / 3.0f;
}

/**
 * @brief clrake逆变换
 * 
 * @param ab 
 * @param uvw 
 */
void foc_inverse_clrake_transform(foc_ab_coord_t *ab, foc_uvw_coord_t *uvw)
{
    uvw->u = ab->alpha;
    uvw->v = (sqrt(3) * ab->beta - ab->alpha) / 2.0f;
    uvw->w = -uvw->u - uvw->v;
}

/**
 * @brief park变换
 * 
 * @param ab 
 * @param dq 
 * @param theta 
 */
void foc_park_transform(foc_ab_coord_t *ab, foc_dq_coord_t *dq, float theta)
{
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);

    dq->d = ab->alpha * cos_theta + ab->beta * sin_theta;
    dq->q = -ab->alpha * sin_theta + ab->beta * cos_theta;
}

/**
 * @brief park逆变换
 * 
 * @param dq 
 * @param ab 
 * @param theta 
 */
void foc_inverse_park_transform(foc_dq_coord_t *dq, foc_ab_coord_t *ab, float theta)
{
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);

    ab->alpha = dq->d * cos_theta - dq->q * sin_theta;
    ab->beta = dq->d * sin_theta + dq->q * cos_theta;
}
