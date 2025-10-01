#ifndef __FOC_H__
#define __FOC_H__

#ifdef __cplusplus
extern "C" {
#endif

typedef struct foc_uvw_coord {
    float u;
    float v;
    float w;
} foc_uvw_coord_t;

typedef struct foc_ab_coord {
    float alpha;
    float beta;
} foc_ab_coord_t;

typedef struct foc_dq_coord {
    float d;
    float q;
} foc_dq_coord_t;

void foc_clrake_transform(foc_uvw_coord_t *uvw, foc_ab_coord_t *ab);
void foc_inverse_clrake_transform(foc_ab_coord_t *ab, foc_uvw_coord_t *uvw);

void foc_park_transform(foc_ab_coord_t *ab, foc_dq_coord_t *dq, float theta);
void foc_inverse_park_transform(foc_dq_coord_t *dq, foc_ab_coord_t *ab, float theta);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_H__ */