#ifndef LIDAR_FOOTPRINT_H
#define LIDAR_FOOTPRINT_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "app_config.h"

#define DECK_CENTER_X_M (-.025f)
#define FRONT_MASK_RADIUS_MM 100
#define REAR_MASK_RADIUS_MM 150

/* Distance from the offset lidar to the measured inscribed deck ellipse for
   each raw degree. Axle coordinates in mm: lidar (+25,0), deck centre
   (-25,0), semi-axes (105,100), raw 180 degrees forward. */
static const uint8_t deck_limit_mm[360] = {
    154, 154, 154, 154, 154, 154, 154, 154, 154, 153, 153, 153,
    152, 152, 152, 151, 151, 150, 150, 149, 149, 148, 148, 147,
    146, 146, 145, 144, 144, 143, 142, 141, 141, 140, 139, 138,
    137, 137, 136, 135, 134, 133, 132, 131, 130, 129, 128, 127,
    126, 125, 124, 124, 123, 122, 121, 120, 119, 118, 117, 116,
    115, 114, 113, 112, 111, 110, 109, 108, 107, 106, 105, 104,
    103, 102, 101, 100, 99, 98, 98, 97, 96, 95, 94, 93,
    92, 92, 91, 90, 89, 88, 87, 87, 86, 85, 84, 84,
    83, 82, 81, 81, 80, 79, 79, 78, 77, 77, 76, 75,
    75, 74, 74, 73, 72, 72, 71, 71, 70, 70, 69, 69,
    68, 68, 67, 67, 66, 66, 65, 65, 65, 64, 64, 63,
    63, 63, 62, 62, 62, 61, 61, 61, 60, 60, 60, 59,
    59, 59, 59, 58, 58, 58, 58, 58, 57, 57, 57, 57,
    57, 56, 56, 56, 56, 56, 56, 56, 55, 55, 55, 55,
    55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55,
    55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55, 55,
    55, 55, 55, 55, 55, 56, 56, 56, 56, 56, 56, 56,
    57, 57, 57, 57, 57, 58, 58, 58, 58, 58, 59, 59,
    59, 59, 60, 60, 60, 61, 61, 61, 62, 62, 62, 63,
    63, 63, 64, 64, 65, 65, 65, 66, 66, 67, 67, 68,
    68, 69, 69, 70, 70, 71, 71, 72, 72, 73, 74, 74,
    75, 75, 76, 77, 77, 78, 79, 79, 80, 81, 81, 82,
    83, 84, 84, 85, 86, 87, 87, 88, 89, 90, 91, 92,
    92, 93, 94, 95, 96, 97, 98, 98, 99, 100, 101, 102,
    103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114,
    115, 116, 117, 118, 119, 120, 121, 122, 123, 124, 124, 125,
    126, 127, 128, 129, 130, 131, 132, 133, 134, 135, 136, 137,
    137, 138, 139, 140, 141, 141, 142, 143, 144, 144, 145, 146,
    146, 147, 148, 148, 149, 149, 150, 150, 151, 151, 152, 152,
    152, 153, 153, 153, 154, 154, 154, 154, 154, 154, 154, 154,
};

/* Repeated local returns in the operator-confirmed clear, stationary log
   20261203-153700-699402 at IMU count 54424. Four mm range tolerance.
   Only listed angle/range pairs extend beyond the inscribed deck. */
typedef struct { uint8_t low, high; } EchoBand;
static const EchoBand cable_echo_mm[360] = {
    [35] = {90, 142},
    [36] = {136, 150},
    [37] = {136, 151},
    [135] = {40, 81},
    [136] = {41, 81},
    [137] = {41, 78},
    [138] = {40, 79},
    [139] = {35, 82},
    [140] = {42, 80},
    [141] = {40, 93},
    [142] = {41, 85},
    [145] = {38, 80},
    [146] = {40, 85},
    [147] = {41, 77},
    [156] = {44, 79},
    [158] = {42, 86},
    [159] = {42, 78},
    [160] = {40, 94},
    [161] = {39, 91},
    [162] = {34, 90},
    [163] = {38, 81},
    [164] = {34, 84},
    [165] = {38, 90},
    [166] = {35, 87},
    [167] = {35, 93},
    [168] = {36, 90},
    [169] = {40, 88},
    [170] = {38, 85},
    [171] = {40, 91},
    [172] = {39, 83},
    [173] = {39, 85},
    [174] = {41, 82},
    [175] = {41, 81},
    [176] = {43, 79},
    [177] = {43, 83},
    [179] = {46, 72},
    [180] = {43, 73},
};

/* Parked at HOME, log 20261203-180002-310974. Only angle/range pairs
   hitting the identified front-left cable cell, plus 4 mm repeatability. */
static const EchoBand front_left_cable_mm[167 - 134 + 1] = {
    [134 - 134] = {66, 101},
    [135 - 134] = {78, 102},
    [136 - 134] = {78, 104},
    [137 - 134] = {75, 104},
    [138 - 134] = {77, 108},
    [139 - 134] = {79, 108},
    [140 - 134] = {77, 110},
    [141 - 134] = {90, 109},
    [142 - 134] = {82, 113},
    [143 - 134] = {70, 120},
    [144 - 134] = {61, 119},
    [148 - 134] = {72, 103},
    [149 - 134] = {69, 106},
    [150 - 134] = {63, 118},
    [151 - 134] = {63, 122},
    [152 - 134] = {64, 118},
    [153 - 134] = {62, 110},
    [154 - 134] = {65, 124},
    [155 - 134] = {67, 114},
    [156 - 134] = {76, 128},
    [157 - 134] = {65, 120},
    [158 - 134] = {83, 121},
    [159 - 134] = {75, 105},
    [160 - 134] = {94, 118},
    [161 - 134] = {88, 121},
    [162 - 134] = {87, 115},
    [163 - 134] = {78, 110},
    [164 - 134] = {81, 111},
    [165 - 134] = {88, 115},
    [166 - 134] = {84, 121},
    [167 - 134] = {91, 111},
};

static inline bool lidar_self_echo(unsigned angle, uint16_t mm)
{
    EchoBand band = cable_echo_mm[angle];
    if (mm <= deck_limit_mm[angle] ||
        (band.high && mm >= band.low && mm <= band.high)) return true;
    if (angle >= 134 && angle <= 167) {
        EchoBand cable = front_left_cable_mm[angle - 134];
        if (cable.high && mm >= cable.low && mm <= cable.high) return true;
    }
    /* Offset from deck centre to lidar, in body axes (forward, left). */
    const float ox = 1000.0f*(LIDAR_X_M-DECK_CENTER_X_M), oy = 1000.0f*LIDAR_Y_M;
    if (mm > REAR_MASK_RADIUS_MM + fabsf(ox) + fabsf(oy)) return false;
    float h = LIDAR_YAW_RAD + LIDAR_ANGLE_SIGN*angle*.01745329252f;
    float forward = ox + mm*cosf(h), left = oy + mm*sinf(h);
    float radius = forward <= .0001f ? REAR_MASK_RADIUS_MM : FRONT_MASK_RADIUS_MM;
    return forward*forward + left*left <= radius*radius + .01f;
}
#endif
