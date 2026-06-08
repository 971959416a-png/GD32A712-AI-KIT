#include "Yolo_Distance.h"
#include <math.h>

/*
 * 根据你的 YOLO 输入分辨率修改
 *
 * 如果是 640x640:
 * IMAGE_WIDTH_CENTER  = 320
 * IMAGE_HEIGHT_CENTER = 320
 *
 * 如果是 720x720:
 * IMAGE_WIDTH_CENTER  = 360
 * IMAGE_HEIGHT_CENTER = 360
 *
 * 如果是 640x480:
 * IMAGE_WIDTH_CENTER  = 320
 * IMAGE_HEIGHT_CENTER = 240
 */
#define IMAGE_WIDTH_CENTER    320.0f
#define IMAGE_HEIGHT_CENTER   320.0f

#define F_WIDTH               661.0f
#define F_HEIGHT              491.0f

#define REAL_HEIGHT           1820.0f
#define DEG_PER_RAD           57.29578f

ObjectBoundary calculate_boundary_angles(int x1, int x2, int y1, int y2)
{
    ObjectBoundary boundary;

    /*
     * 保证 x1 是左边界，x2 是右边界
     */
    if (x1 > x2) {
        int t = x1;
        x1 = x2;
        x2 = t;
    }

    /*
     * 保证 y1 是上边界，y2 是下边界
     */
    if (y1 > y2) {
        int t = y1;
        y1 = y2;
        y2 = t;
    }

    /*
     * 1. 计算水平角度
     *
     * 图像中心左边是负角度
     * 图像中心右边是正角度
     */
    float offset_left  = (float)x1 - IMAGE_WIDTH_CENTER;
    float offset_right = (float)x2 - IMAGE_WIDTH_CENTER;

    boundary.left_angle  = atanf(offset_left  / F_WIDTH) * DEG_PER_RAD;
    boundary.right_angle = atanf(offset_right / F_WIDTH) * DEG_PER_RAD;
    boundary.span_angle  = boundary.right_angle - boundary.left_angle;

    /*
     * 2. 计算垂直角度
     *
     * 图像 y 坐标是向下增加
     * 所以上方用 IMAGE_HEIGHT_CENTER - y
     *
     * 上方为正角度
     * 下方为负角度
     */
    float offset_top    = IMAGE_HEIGHT_CENTER - (float)y1;
    float offset_bottom = IMAGE_HEIGHT_CENTER - (float)y2;

    boundary.top_angle    = atanf(offset_top    / F_HEIGHT) * DEG_PER_RAD;
    boundary.bottom_angle = atanf(offset_bottom / F_HEIGHT) * DEG_PER_RAD;

    /*
     * 3. 根据目标像素高度估算距离
     */
    int pixel_h = y2 - y1;

    if (pixel_h < 1) {
        pixel_h = 1;
    }

    boundary.pixel_h = pixel_h;

    boundary.distance = (REAL_HEIGHT * F_HEIGHT) / (float)pixel_h;

    return boundary;
}