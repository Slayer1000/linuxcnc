/********************************************************************
* Description: cyclokins.c
*   Switchable kinematics for mills with up to two rotary joints in the
*   head and up to two rotary joints in the table.
*
*   Every rotary is a line: a direction v (at angle 0) and a point on it.
*   Which coordinate turns it (A, B or C) is set by the pin <chain>-axis
*   (0 = not present, 1 = A, 2 = B, 3 = C).  This describes fork and
*   offset heads, one-sided heads, 45 degree nutating heads and tables
*   (v at an angle) and tilting tables in any position with one module.
*
*   Chains (HAL prefix cyclokins.):
*     head1   outer head rotary (carried by the Z slide)
*     head2   inner head rotary (carried by head1, carries the spindle)
*         point head<n>-px/py/pz relative to the spindle nose at joint 0
*     table1  outer table rotary (carried by the X/Y table)
*     table2  inner table rotary (carries the work)
*         point table<n>-px/py/pz in machine coordinates at joint 0
*   Right handed rotation about v; a chain's inner axis turns with the
*   outer one.
*
*   Tool direction d = tool-dx/dy/dz (tip to holder with every head rotary
*   at 0, default 0,0,1).  Set it for a tool that does not point along Z
*   at zero, e.g. d = 1,0,0 for the milling head of a mill-turn lathe or
*   d = 0,1,0 for a horizontal spindle.
*
*   Geometry (L = tool-length, the tool offset in effect):
*     head:  h = H(-L d)       tool tip relative to the joint position
*     table: m = T(p)          work point p -> machine
*     inverse: joints = T(pose - (0,0,L)) - h
*     forward: pose   = T^-1(joints + h) + (0,0,L)
*   With every rotary at 0 the tool center point and identity agree.
*
*   switchkins: type 0 is the tool center point kinematics, type 1 is
*   identity and type 2 userkins; sparm=identityfirst swaps 0 and 1.
*
* License: GPL Version 2
* System: Linux
*
* Copyright (c) 2026 All rights reserved.
********************************************************************/

#include <rtapi.h>
#include <rtapi_math.h>
#include <rtapi_string.h>
#include <hal.h>
#include <emcmotcfg.h>

#include <switchkins.h>
#include "userkfuncs.h"

#define CHAIN(n) \
    { n "-axis", KINS_PARAM_SINT, KINS_IN, 0, {.s=0} }, \
    { n "-vx",   KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} }, \
    { n "-vy",   KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} }, \
    { n "-vz",   KINS_PARAM_REAL, KINS_IN, 0, {.r=1.0} }, \
    { n "-px",   KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} }, \
    { n "-py",   KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} }, \
    { n "-pz",   KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} }

static const kins_param_desc cyclo_params[] = {
    { "tool-length", KINS_PARAM_REAL, KINS_IN, 1, {.r=0.0} },
    CHAIN("head1"), CHAIN("head2"), CHAIN("table1"), CHAIN("table2"),
    { "tool-dx", KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} },
    { "tool-dy", KINS_PARAM_REAL, KINS_IN, 0, {.r=0.0} },
    { "tool-dz", KINS_PARAM_REAL, KINS_IN, 0, {.r=1.0} },
};
enum { P_TOOL = 0, P_HEAD1 = 1, P_HEAD2 = 8, P_TABLE1 = 15, P_TABLE2 = 22, P_TOOLD = 29, P_CHAIN = 7 };

#define JX (p->joint_of_axis[0])
#define JY (p->joint_of_axis[1])
#define JZ (p->joint_of_axis[2])
#define JA (p->joint_of_axis[3])
#define JB (p->joint_of_axis[4])
#define JC (p->joint_of_axis[5])
#define JU (p->joint_of_axis[6])
#define JV (p->joint_of_axis[7])
#define JW (p->joint_of_axis[8])

/* One rotary: its rotation at the present angle and a point on its axis. */
typedef struct {
    int    on;
    double R[3][3];
    double c[3];
} rax;

static void rax_set(const kins_params *p, int base, const double abc[3], rax *r)
{
    const double *g = &p->geometry[base];
    int letter = (int)g[0];
    double x = g[1], y = g[2], z = g[3], n, ang, cs, sn, C;

    r->on = (letter >= 1 && letter <= 3);
    r->c[0] = g[4]; r->c[1] = g[5]; r->c[2] = g[6];
    n = sqrt(x * x + y * y + z * z);
    if (!r->on || n < 1e-12) {
        r->on = 0;
        memset(r->R, 0, sizeof(r->R));
        r->R[0][0] = r->R[1][1] = r->R[2][2] = 1.0;
        return;
    }
    x /= n; y /= n; z /= n;
    ang = abc[letter - 1] * TO_RAD;
    cs = cos(ang); sn = sin(ang); C = 1.0 - cs;
    r->R[0][0] = cs + x * x * C;     r->R[0][1] = x * y * C - z * sn; r->R[0][2] = x * z * C + y * sn;
    r->R[1][0] = y * x * C + z * sn; r->R[1][1] = cs + y * y * C;     r->R[1][2] = y * z * C - x * sn;
    r->R[2][0] = z * x * C - y * sn; r->R[2][1] = z * y * C + x * sn; r->R[2][2] = cs + z * z * C;
}

/* Turn a point (point=1) or a direction (point=0) about the axis; inv turns back. */
static void rax_apply(const rax *r, double v[3], int point, int inv)
{
    double a[3], o[3];
    int i;

    if (!r->on) { return; }
    for (i = 0; i < 3; i++) { a[i] = point ? v[i] - r->c[i] : v[i]; }
    for (i = 0; i < 3; i++) {
        o[i] = inv ? r->R[0][i] * a[0] + r->R[1][i] * a[1] + r->R[2][i] * a[2]
                   : r->R[i][0] * a[0] + r->R[i][1] * a[1] + r->R[i][2] * a[2];
    }
    for (i = 0; i < 3; i++) { v[i] = point ? o[i] + r->c[i] : o[i]; }
}

typedef struct { rax h1, h2, t1, t2; double L; double d[3]; } chains;

static void chains_set(const kins_params *p, const double abc[3], chains *k)
{
    rax_set(p, P_HEAD1, abc, &k->h1);
    rax_set(p, P_HEAD2, abc, &k->h2);
    rax_set(p, P_TABLE1, abc, &k->t1);
    rax_set(p, P_TABLE2, abc, &k->t2);
    k->L = p->tool.tran.z;
    {
        const double *g = &p->geometry[P_TOOLD];
        double n = sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
        if (n < 1e-12) {
            k->d[0] = 0; k->d[1] = 0; k->d[2] = 1;
        } else {
            k->d[0] = g[0] / n; k->d[1] = g[1] / n; k->d[2] = g[2] / n;
        }
    }
}

/* Tool tip relative to the spindle nose at joint 0, inner rotary first. */
static void head_offset(const chains *k, double h[3])
{
    h[0] = -k->L * k->d[0]; h[1] = -k->L * k->d[1]; h[2] = -k->L * k->d[2];
    rax_apply(&k->h2, h, 1, 0);
    rax_apply(&k->h1, h, 1, 0);
}

/* Work point -> machine, inner table rotary first, and back. */
static void table_fwd(const chains *k, double v[3], int point)
{
    rax_apply(&k->t2, v, point, 0);
    rax_apply(&k->t1, v, point, 0);
}

static void table_inv(const chains *k, double v[3], int point)
{
    rax_apply(&k->t1, v, point, 1);
    rax_apply(&k->t2, v, point, 1);
}

static void joints_abc(const kins_params *p, const double *joints, double abc[3])
{
    abc[0] = (JA != -1) ? joints[JA] : 0;
    abc[1] = (JB != -1) ? joints[JB] : 0;
    abc[2] = (JC != -1) ? joints[JC] : 0;
}

static int cyclo_forward(const kins_params *p, kins_scratch *s,
                         const double *joints, EmcPose *pos,
                         const KINEMATICS_FORWARD_FLAGS *fflags,
                         KINEMATICS_INVERSE_FLAGS *iflags)
{
    double abc[3], h[3], m[3];
    chains k;
    (void)s; (void)fflags; (void)iflags;

    joints_abc(p, joints, abc);
    chains_set(p, abc, &k);
    head_offset(&k, h);
    m[0] = joints[JX] + h[0];
    m[1] = joints[JY] + h[1];
    m[2] = joints[JZ] + h[2];
    table_inv(&k, m, 1);
    pos->tran.x = m[0];
    pos->tran.y = m[1];
    pos->tran.z = m[2] + k.L;
    pos->a = abc[0];
    pos->b = abc[1];
    pos->c = abc[2];
    pos->u = (JU != -1) ? joints[JU] : 0;
    pos->v = (JV != -1) ? joints[JV] : 0;
    pos->w = (JW != -1) ? joints[JW] : 0;
    return 0;
}

static int cyclo_inverse(const kins_params *p, kins_scratch *s,
                         const EmcPose *pos, double *joints,
                         const KINEMATICS_INVERSE_FLAGS *iflags,
                         KINEMATICS_FORWARD_FLAGS *fflags)
{
    double abc[3], h[3], m[3];
    chains k;
    EmcPose P;
    (void)s; (void)iflags; (void)fflags;

    abc[0] = pos->a; abc[1] = pos->b; abc[2] = pos->c;
    chains_set(p, abc, &k);
    m[0] = pos->tran.x;
    m[1] = pos->tran.y;
    m[2] = pos->tran.z - k.L;
    table_fwd(&k, m, 1);
    head_offset(&k, h);
    P = *pos;
    P.tran.x = m[0] - h[0];
    P.tran.y = m[1] - h[1];
    P.tran.z = m[2] - h[2];
    return kinsPoseToMappedJoints(p, &P, joints);
}

/* Rotation that takes Z to the tool direction d (columns ex, ey, ez). */
static void tool_base(const chains *k, double ex[3], double ey[3], double ez[3])
{
    double x = -k->d[1], y = k->d[0];          /* axis z x d (no z part) */
    double s = sqrt(x * x + y * y), c = k->d[2], C, ang;
    double M[3][3];
    int i;

    if (s < 1e-12) {
        ex[0] = 1; ex[1] = 0; ex[2] = 0;
        ey[0] = 0; ey[1] = (c > 0) ? 1 : -1; ey[2] = 0;
        ez[0] = 0; ez[1] = 0; ez[2] = (c > 0) ? 1 : -1;
        return;
    }
    x /= s; y /= s;
    ang = atan2(s, c);
    c = cos(ang); s = sin(ang); C = 1.0 - c;
    M[0][0] = c + x * x * C; M[0][1] = x * y * C;     M[0][2] = y * s;
    M[1][0] = y * x * C;     M[1][1] = c + y * y * C; M[1][2] = -x * s;
    M[2][0] = -y * s;        M[2][1] = x * s;         M[2][2] = c;
    for (i = 0; i < 3; i++) { ex[i] = M[i][0]; ey[i] = M[i][1]; ez[i] = M[i][2]; }
}

/* Columns of a rotation from the images of the unit vectors. */
static void frame_from(const chains *k, int table, PmRotationMatrix *rot)
{
    double ex[3] = {1, 0, 0}, ey[3] = {0, 1, 0}, ez[3] = {0, 0, 1};

    if (!table) { tool_base(k, ex, ey, ez); }
    if (table) {
        table_fwd(k, ex, 0); table_fwd(k, ey, 0); table_fwd(k, ez, 0);
    } else {
        rax_apply(&k->h2, ex, 0, 0); rax_apply(&k->h1, ex, 0, 0);
        rax_apply(&k->h2, ey, 0, 0); rax_apply(&k->h1, ey, 0, 0);
        rax_apply(&k->h2, ez, 0, 0); rax_apply(&k->h1, ez, 0, 0);
    }
    rot->x.x = ex[0]; rot->x.y = ex[1]; rot->x.z = ex[2];
    rot->y.x = ey[0]; rot->y.y = ey[1]; rot->y.z = ey[2];
    rot->z.x = ez[0]; rot->z.y = ez[1]; rot->z.z = ez[2];
}

// Work frame: the rotation that takes the work into the machine, the
// table chain (as maxkins: a C table with v = (0,0,-1) gives Rz(-C)).
static int cyclo_work_frame(const kins_params *p, const double *joints,
                            PmRotationMatrix *rot,
                            const KINEMATICS_FORWARD_FLAGS *fflags)
{
    double abc[3];
    chains k;
    (void)fflags;
    joints_abc(p, joints, abc);
    chains_set(p, abc, &k);
    frame_from(&k, 1, rot);
    return 0;
}

// Tool frame: the rotation of the head chain; the third column is the
// tool axis from the tip towards the holder.
static int cyclo_tool_frame(const kins_params *p, const double *joints,
                            PmRotationMatrix *rot,
                            const KINEMATICS_FORWARD_FLAGS *fflags)
{
    double abc[3];
    chains k;
    (void)fflags;
    joints_abc(p, joints, abc);
    chains_set(p, abc, &k);
    frame_from(&k, 0, rot);
    return 0;
}

static const kins_ops cyclo_ops = {
    .forward  = cyclo_forward,
    .inverse  = cyclo_inverse,
    .work     = cyclo_work_frame,
    .tool     = cyclo_tool_frame,
    .native   = &TOOL_FRAME_SPINDLE,
    .primary  = 1,
};

int switchkinsSetup(kparms *kp,
                    KS *kset0, KS *kset1, KS *kset2,
                    KF *kfwd0, KF *kfwd1, KF *kfwd2,
                    KI *kinv0, KI *kinv1, KI *kinv2)
{
    (void)kset0; (void)kset1; (void)kset2;
    (void)kfwd0; (void)kfwd1; (void)kfwd2;
    (void)kinv0; (void)kinv1; (void)kinv2;
    kp->kinsname    = "cyclokins"; // must match the module file name
    kp->halprefix   = "cyclokins";
    kp->required_coordinates = "xyz";
    kp->allow_duplicates     = 1;
    kp->max_joints           = EMCMOT_MAX_JOINTS;
    kp->params               = cyclo_params;
    kp->nparams              = sizeof(cyclo_params) / sizeof(cyclo_params[0]);

    if (kp->sparm && strstr(kp->sparm, "identityfirst")) {
        rtapi_print_msg(RTAPI_MSG_INFO, "cyclokins: switchkins-type 0 is IDENTITY\n");
        switchkinsRegisterOps(0, &KINS_IDENTITY_OPS);
        switchkinsRegisterOps(1, &cyclo_ops);
    } else {
        rtapi_print_msg(RTAPI_MSG_INFO, "cyclokins: switchkins-type 0 is %s\n", kp->kinsname);
        switchkinsRegisterOps(0, &cyclo_ops);
        switchkinsRegisterOps(1, &KINS_IDENTITY_OPS);
    }
    switchkinsRegisterOps(2, &USERK_OPS);
    return 0;
}
