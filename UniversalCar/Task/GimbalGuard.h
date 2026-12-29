#pragma once
#include <math.h>
#include <stdint.h>

/* Group numbers and axes match tools/gimbal/plan.js. Half sizes in mm. */
typedef struct {
    uint8_t group;
    float x, y, z, w, d, t;
} GuardBox;

/* Deliberately absent until a measured configuration has been exported. */
#include "GimbalGeometry.h"

#define GC_COUNT (sizeof(gc_boxes) / sizeof(gc_boxes[0]))

/* GuardBox arrays and sub-box ranges are generated together. */
#if !defined(GC_DETAIL_VERSION) || GC_DETAIL_VERSION != 1
#error Regenerate GimbalGeometry.h from the 3B collision planner
#endif
typedef struct {
    float c,s,ac,as,half,margin;
    float lift,dh,ext,de;
} GuardPose;

typedef struct {
    float u,v,w,d,z,t,pad,radius;
} GuardWorld;

static inline GuardWorld Guard_Transform(const GuardBox *b, const GuardPose *p)
{
    float x=b->x, w=b->w, z=b->z, t=b->t;
    if (b->group>=2) { z+=p->lift; t+=p->dh; }
    if (b->group>=3) { x+=p->ext; w+=p->de; }
    const float rx=fabsf(x)+w, ry=fabsf(b->y)+b->d;
    const float radius=sqrtf(rx*rx+ry*ry);
    GuardWorld a={gc_pivot[0]+p->c*x-p->s*b->y, gc_pivot[1]+p->s*x+p->c*b->y,
                  w,b->d,z,t,p->margin+radius*p->half,radius};
    return a;
}

/* A separating axis or a disjoint radial interval certifies the whole step. */
static inline int Guard_Overlap(const GuardWorld *a,const GuardBox *b,
                                const GuardPose *p,int yawOnly)
{
    if(fabsf(a->z-b->z)>a->t+b->t+p->margin)return 0;
    const float dx=a->u-b->x,dy=a->v-b->y;
    if(fabsf(dx)>b->w+p->ac*a->w+p->as*a->d+a->pad ||
       fabsf(dy)>b->d+p->as*a->w+p->ac*a->d+a->pad ||
       fabsf(p->c*dx+p->s*dy)>a->w+p->ac*b->w+p->as*b->d+a->pad ||
       fabsf(p->c*dy-p->s*dx)>a->d+p->as*b->w+p->ac*b->d+a->pad)return 0;
    if(yawOnly){
        float x=fabsf(b->x-gc_pivot[0])-b->w,y=fabsf(b->y-gc_pivot[1])-b->d;
        if(x<0)x=0;
        if(y<0)y=0;
        const float r=a->radius+p->margin;
        if(x*x+y*y>r*r)return 0;
    }
    return 1;
}

static int Guard_Detail(unsigned i,unsigned j,const GuardPose *p)
{
    const int yawOnly=gc_boxes[i].group==1;
    for(unsigned u=gc_offset[i];u<gc_offset[i+1];++u){
        const GuardWorld a=Guard_Transform(&gc_detail[u],p);
        if(!Guard_Overlap(&a,&gc_boxes[j],p,yawOnly))continue;
        for(unsigned v=gc_offset[j];v<gc_offset[j+1];++v)
            if(Guard_Overlap(&a,&gc_detail[v],p,yawOnly))return 1;
    }
    return 0;
}

/* The tool and carriage share lift, and all internal pairs share yaw. */
static inline int Guard_Local(const GuardBox *a,const GuardBox *b,const GuardPose *p)
{
    if(fabsf(a->x+p->ext-b->x)>a->w+p->de+b->w+p->margin ||
       fabsf(a->y-b->y)>a->d+b->d+p->margin)return 0;
    float z=a->z-b->z,t=a->t+b->t;
    if(b->group==1){z+=p->lift;t+=p->dh;}
    return fabsf(z)<=t+p->margin;
}

static int Guard_Internal(const GuardPose *p)
{
    for(unsigned i=0;i<GC_COUNT;i++){
        if(gc_boxes[i].group!=4)continue;
        for(unsigned j=0;j<GC_COUNT;j++){
            if(gc_boxes[j].group!=1&&gc_boxes[j].group!=2)continue;
            if(!Guard_Local(&gc_boxes[i],&gc_boxes[j],p))continue;
            for(unsigned u=gc_offset[i];u<gc_offset[i+1];++u)
                for(unsigned v=gc_offset[j];v<gc_offset[j+1];++v)
                    if(Guard_Local(&gc_detail[u],&gc_detail[v],p))return 0;
        }
    }
    return 1;
}

typedef char Guard_CountFitsMask[(GC_COUNT<=64)?1:-1];

/* Check the entire independent stopping envelope, even on direction changes.
   Return zero on invalid feedback or contact. No allocation or stored pose. */
static int Guard_Allows(const float q[3], const float direction[3])
{
    float p[3], span[3];
    for (unsigned i = 0; i < 3; ++i) {
        /* Keep one stop distance on both sides for residual velocity.
           Reserve one extra in the requested direction so reversing
           normally remains possible after a guarded stop. */
        float shift = direction[i] > 0 ? 0.5f : direction[i] < 0 ? -0.5f : 0;
        float center = q[i] + shift * gc_stop[i];
        float radius = (1.0f + fabsf(shift)) * gc_stop[i];
        if (!(gc_stop[i] > 0 && center - radius >= gc_limits[i][0] &&
              center + radius <= gc_limits[i][1]))
            return 0;
        p[i] = gc_zero[i] + gc_scale[i] * center;
        span[i] = fabsf(gc_scale[i]) * radius;
    }
    const float rad = 0.01745329252f;
    const unsigned steps = direction[0] == 0 ? GC_STEPS : GC_MOVING_STEPS;
    GuardPose pose={0};
    pose.half=span[0]*rad/steps;
    pose.margin=gc_margin+0.01f;
    pose.lift=p[1]; pose.dh=span[1];
    pose.ext=p[2]; pose.de=span[2];
    if(!Guard_Internal(&pose))return 0;

    /* Compute the Z candidate list once. Only the azimuth changes per step. */
    /* Single caller: chassis task. Keep scratch off the 256-word stack. */
    static uint32_t mask[GC_COUNT][2];
    for(unsigned i=0;i<GC_COUNT;i++){
        const GuardBox *x=&gc_boxes[i];
        mask[i][0]=mask[i][1]=0;
        if(x->group==0||x->group==5)continue;
        float z=x->z,t=x->t;
        if(x->group>=2){z+=pose.lift;t+=pose.dh;}
        for(unsigned j=0;j<GC_COUNT;j++){
            const GuardBox *y=&gc_boxes[j];
            if(y->group!=0 && !(y->group==5&&x->group!=1))continue;
            if(fabsf(z-y->z)<=t+y->t+pose.margin)
                mask[i][j>>5]|=(uint32_t)1<<(j&31);
        }
    }
    for(unsigned k=0;k<steps;k++){
        const float a=(p[0]-span[0])*rad+(2*k+1)*pose.half;
        pose.c=cosf(a); pose.s=sinf(a);
        pose.ac=fabsf(pose.c); pose.as=fabsf(pose.s);
        for(unsigned i=0;i<GC_COUNT;i++){
            if(!(mask[i][0]|mask[i][1]))continue;
            const GuardWorld x=Guard_Transform(&gc_boxes[i],&pose);
            for(unsigned j=0;j<GC_COUNT;j++){
                if(!(mask[i][j>>5]&((uint32_t)1<<(j&31))))continue;
                if(Guard_Overlap(&x,&gc_boxes[j],&pose,gc_boxes[i].group==1) &&
                   Guard_Detail(i,j,&pose))return 0;
            }
        }
    }
    return 1;
}
