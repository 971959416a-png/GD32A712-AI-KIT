#ifndef Yolo_Distance_H
#define Yolo_Distance_H


typedef struct {
		 float distance;      // 距离，单位 mm

    float left_angle;    // 目标左边界水平角度
    float right_angle;   // 目标右边界水平角度

    float top_angle;     // 目标上边界垂直角度
    float bottom_angle;  // 目标下边界垂直角度

    float span_angle;    // 水平角度跨度

    int pixel_h;         // 目标像素高度
} ObjectBoundary;
ObjectBoundary calculate_boundary_angles(int x1, int x2, int y1, int y2);
#endif