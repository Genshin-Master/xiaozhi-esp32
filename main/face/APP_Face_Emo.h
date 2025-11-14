#ifndef __APP_FACE_EMO_H__
#define __APP_FACE_EMO_H__

#include <stdint.h>
#include <string>
#include <string_view>
#include "APP_Face_Data.h"

class FaceEmo
{
public:
    FaceEmo();
    static void displayEmo(App_Face_Emo_e emo);
    // 通过情绪类别字符串调用 (例如 "happy","angry" 等)，
    // 若类别含多个变体则随机选择 1~5 中已有的数据（缺失回退规则沿用实现）
    static void displayEmo(const char *category);
    static void displayEmo(const std::string &category);
    static void displayEmoMCP(const uint32_t emo);
    // void displayEmo(std::string_view category);
    static void setMouthShape(Mouse_Shape_e shape);
    static void setEyeOpen(float left, float right);
    static void setEyePosition(float xLeft, float yLeft, float xRight, float yRight);
    static void setEyePosition(float modulus, float angle);
    static void setEyebrowPosition(float leftPeri, float leftCenter, float rightCenter, float rightPeri);
    static void setMouthCorner(float leftUpDown, float leftFrontBack, float rightUpDown, float rightFrontBack);
    static void blinkEyes(uint8_t eyeID);
    static void PickEyebrow(uint8_t style);
    static void MoveMouthCorner(uint8_t style);
    static void resetAll();
    static void resetAllAsync();
};

#endif /* __APP_FACE_EMO_H__ */
