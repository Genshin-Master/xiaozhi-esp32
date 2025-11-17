#ifndef __APP_FACE_DATA_H__
#define __APP_FACE_DATA_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

        typedef enum
        {
                // 共计50种枚举 25种表情枚举 以及25种表情枚举的过渡态
                // happy,变为为7个
                APP_FACE_HAPPY_1 = 0,
                APP_FACE_HAPPY_2,
                APP_FACE_HAPPY_3,
                APP_FACE_HAPPY_4,
                APP_FACE_HAPPY_5,
                APP_FACE_HAPPY_6,
                APP_FACE_HAPPY_7,

                // angry
                APP_FACE_ANGRY_1,
                APP_FACE_ANGRY_2,
                APP_FACE_ANGRY_3,
                APP_FACE_ANGRY_4,
                APP_FACE_ANGRY_5,

                // sad
                APP_FACE_SAD_1,
                APP_FACE_SAD_2,
                APP_FACE_SAD_3,
                APP_FACE_SAD_4,
                APP_FACE_SAD_5,

                // funny
                APP_FACE_FUNNY_1,
                APP_FACE_FUNNY_2,
                APP_FACE_FUNNY_3,
                APP_FACE_FUNNY_4,
                APP_FACE_FUNNY_5,

                // neutral
                APP_FACE_NEUTRAL_1,
                APP_FACE_NEUTRAL_2,
                APP_FACE_NEUTRAL_3,
                APP_FACE_NEUTRAL_4,
                APP_FACE_NEUTRAL_5,

                // surprise
                APP_FACE_SURPRISE_1,
                APP_FACE_SURPRISE_2,
                APP_FACE_SURPRISE_3,
                APP_FACE_SURPRISE_4,
                APP_FACE_SURPRISE_5,

                // fear
                APP_FACE_FEAR_1,
                APP_FACE_FEAR_2,
                APP_FACE_FEAR_3,
                APP_FACE_FEAR_4,
                APP_FACE_FEAR_5,

                // disgust
                APP_FACE_DESPISE_1,
                APP_FACE_DESPISE_2,
                APP_FACE_DESPISE_3,
                APP_FACE_DESPISE_4,
                APP_FACE_DESPISE_5,

                // shame
                APP_FACE_SHAME_1,
                APP_FACE_SHAME_2,
                APP_FACE_SHAME_3,
                APP_FACE_SHAME_4,
                APP_FACE_SHAME_5,

                // anxiety
                APP_FACE_ANXIETY_1,
                APP_FACE_ANXIETY_2,
                APP_FACE_ANXIETY_3,
                APP_FACE_ANXIETY_4,
                APP_FACE_ANXIETY_5,

                // laughing
                APP_FACE_LAUGHING_1,
                APP_FACE_LAUGHING_2,
                APP_FACE_LAUGHING_3,
                APP_FACE_LAUGHING_4,
                APP_FACE_LAUGHING_5,

                // crying
                APP_FACE_CRYING_1,
                APP_FACE_CRYING_2,
                APP_FACE_CRYING_3,
                APP_FACE_CRYING_4,
                APP_FACE_CRYING_5,

                // loving
                APP_FACE_LOVING_1,
                APP_FACE_LOVING_2,
                APP_FACE_LOVING_3,
                APP_FACE_LOVING_4,
                APP_FACE_LOVING_5,

                // embarrassed
                APP_FACE_EMBARRASSED_1,
                APP_FACE_EMBARRASSED_2,
                APP_FACE_EMBARRASSED_3,
                APP_FACE_EMBARRASSED_4,
                APP_FACE_EMBARRASSED_5,

                // shocked
                APP_FACE_SHOCKED_1,
                APP_FACE_SHOCKED_2,
                APP_FACE_SHOCKED_3,
                APP_FACE_SHOCKED_4,
                APP_FACE_SHOCKED_5,

                // thinking
                APP_FACE_THINKING_1,
                APP_FACE_THINKING_2,
                APP_FACE_THINKING_3,
                APP_FACE_THINKING_4,
                APP_FACE_THINKING_5,

                // winking
                APP_FACE_WINKING_1,
                APP_FACE_WINKING_2,
                APP_FACE_WINKING_3,
                APP_FACE_WINKING_4,
                APP_FACE_WINKING_5,

                // cool
                APP_FACE_COOL_1,
                APP_FACE_COOL_2,
                APP_FACE_COOL_3,
                APP_FACE_COOL_4,
                APP_FACE_COOL_5,

                // relaxed
                APP_FACE_RELAXED_1,
                APP_FACE_RELAXED_2,
                APP_FACE_RELAXED_3,
                APP_FACE_RELAXED_4,
                APP_FACE_RELAXED_5,

                // delicious
                APP_FACE_DELICIOUS_1,
                APP_FACE_DELICIOUS_2,
                APP_FACE_DELICIOUS_3,
                APP_FACE_DELICIOUS_4,
                APP_FACE_DELICIOUS_5,

                // kissy
                APP_FACE_KISSY_1,
                APP_FACE_KISSY_2,
                APP_FACE_KISSY_3,
                APP_FACE_KISSY_4,
                APP_FACE_KISSY_5,

                // confident
                APP_FACE_CONFIDENT_1,
                APP_FACE_CONFIDENT_2,
                APP_FACE_CONFIDENT_3,
                APP_FACE_CONFIDENT_4,
                APP_FACE_CONFIDENT_5,

                // sleepy
                APP_FACE_SLEEPY_1,
                APP_FACE_SLEEPY_2,
                APP_FACE_SLEEPY_3,
                APP_FACE_SLEEPY_4,
                APP_FACE_SLEEPY_5,

                // silly
                APP_FACE_SILLY_1,
                APP_FACE_SILLY_2,
                APP_FACE_SILLY_3,
                APP_FACE_SILLY_4,
                APP_FACE_SILLY_5,

                // confused
                APP_FACE_CONFUSED_1,
                APP_FACE_CONFUSED_2,
                APP_FACE_CONFUSED_3,
                APP_FACE_CONFUSED_4,
                APP_FACE_CONFUSED_5,

                //---------------过渡态枚举-----------------------------

                // happy_first
                APP_FACE_HAPPY_FIRST_1,
                APP_FACE_HAPPY_FIRST_2,
                APP_FACE_HAPPY_FIRST_3,
                APP_FACE_HAPPY_FIRST_4,
                APP_FACE_HAPPY_FIRST_5,
                APP_FACE_HAPPY_FIRST_6,
                APP_FACE_HAPPY_FIRST_7,

                // angry_first
                APP_FACE_ANGRY_FIRST_1,
                APP_FACE_ANGRY_FIRST_2,
                APP_FACE_ANGRY_FIRST_3,
                APP_FACE_ANGRY_FIRST_4,
                APP_FACE_ANGRY_FIRST_5,

                // sad_first
                APP_FACE_SAD_FIRST_1,
                APP_FACE_SAD_FIRST_2,
                APP_FACE_SAD_FIRST_3,
                APP_FACE_SAD_FIRST_4,
                APP_FACE_SAD_FIRST_5,
                // funny_first
                APP_FACE_FUNNY_FIRST_1,
                APP_FACE_FUNNY_FIRST_2,
                APP_FACE_FUNNY_FIRST_3,
                APP_FACE_FUNNY_FIRST_4,
                APP_FACE_FUNNY_FIRST_5,
                // neutral_first
                APP_FACE_NEUTRAL_FIRST_1,
                APP_FACE_NEUTRAL_FIRST_2,
                APP_FACE_NEUTRAL_FIRST_3,
                APP_FACE_NEUTRAL_FIRST_4,
                APP_FACE_NEUTRAL_FIRST_5,
                // surprise_first
                APP_FACE_SURPRISE_FIRST_1,
                APP_FACE_SURPRISE_FIRST_2,
                APP_FACE_SURPRISE_FIRST_3,
                APP_FACE_SURPRISE_FIRST_4,
                APP_FACE_SURPRISE_FIRST_5,
                // fear_first
                APP_FACE_FEAR_FIRST_1,
                APP_FACE_FEAR_FIRST_2,
                APP_FACE_FEAR_FIRST_3,
                APP_FACE_FEAR_FIRST_4,
                APP_FACE_FEAR_FIRST_5,
                // disgust_first
                APP_FACE_DESPISE_FIRST_1,
                APP_FACE_DESPISE_FIRST_2,
                APP_FACE_DESPISE_FIRST_3,
                APP_FACE_DESPISE_FIRST_4,
                APP_FACE_DESPISE_FIRST_5,
                // shame_first
                APP_FACE_SHAME_FIRST_1,
                APP_FACE_SHAME_FIRST_2,
                APP_FACE_SHAME_FIRST_3,
                APP_FACE_SHAME_FIRST_4,
                APP_FACE_SHAME_FIRST_5,
                // anxiety_first
                APP_FACE_ANXIETY_FIRST_1,
                APP_FACE_ANXIETY_FIRST_2,
                APP_FACE_ANXIETY_FIRST_3,
                APP_FACE_ANXIETY_FIRST_4,
                APP_FACE_ANXIETY_FIRST_5,
                // laughing_first
                APP_FACE_LAUGHING_FIRST_1,
                APP_FACE_LAUGHING_FIRST_2,
                APP_FACE_LAUGHING_FIRST_3,
                APP_FACE_LAUGHING_FIRST_4,
                APP_FACE_LAUGHING_FIRST_5,
                // crying_first
                APP_FACE_CRYING_FIRST_1,
                APP_FACE_CRYING_FIRST_2,
                APP_FACE_CRYING_FIRST_3,
                APP_FACE_CRYING_FIRST_4,
                APP_FACE_CRYING_FIRST_5,
                // loving_first
                APP_FACE_LOVING_FIRST_1,
                APP_FACE_LOVING_FIRST_2,
                APP_FACE_LOVING_FIRST_3,
                APP_FACE_LOVING_FIRST_4,
                APP_FACE_LOVING_FIRST_5,
                // embarrassed_first
                APP_FACE_EMBARRASSED_FIRST_1,
                APP_FACE_EMBARRASSED_FIRST_2,
                APP_FACE_EMBARRASSED_FIRST_3,
                APP_FACE_EMBARRASSED_FIRST_4,
                APP_FACE_EMBARRASSED_FIRST_5,
                // shocked_first
                APP_FACE_SHOCKED_FIRST_1,
                APP_FACE_SHOCKED_FIRST_2,
                APP_FACE_SHOCKED_FIRST_3,
                APP_FACE_SHOCKED_FIRST_4,
                APP_FACE_SHOCKED_FIRST_5,
                // thinking_first
                APP_FACE_THINKING_FIRST_1,
                APP_FACE_THINKING_FIRST_2,
                APP_FACE_THINKING_FIRST_3,
                APP_FACE_THINKING_FIRST_4,
                APP_FACE_THINKING_FIRST_5,
                // winking_first
                APP_FACE_WINKING_FIRST_1,
                APP_FACE_WINKING_FIRST_2,
                APP_FACE_WINKING_FIRST_3,
                APP_FACE_WINKING_FIRST_4,
                APP_FACE_WINKING_FIRST_5,
                // cool_first
                APP_FACE_COOL_FIRST_1,
                APP_FACE_COOL_FIRST_2,
                APP_FACE_COOL_FIRST_3,
                APP_FACE_COOL_FIRST_4,
                APP_FACE_COOL_FIRST_5,
                // relaxed_first
                APP_FACE_RELAXED_FIRST_1,
                APP_FACE_RELAXED_FIRST_2,
                APP_FACE_RELAXED_FIRST_3,
                APP_FACE_RELAXED_FIRST_4,
                APP_FACE_RELAXED_FIRST_5,
                // delicious_first
                APP_FACE_DELICIOUS_FIRST_1,
                APP_FACE_DELICIOUS_FIRST_2,
                APP_FACE_DELICIOUS_FIRST_3,
                APP_FACE_DELICIOUS_FIRST_4,
                APP_FACE_DELICIOUS_FIRST_5,
                // kissy_first
                APP_FACE_KISSY_FIRST_1,
                APP_FACE_KISSY_FIRST_2,
                APP_FACE_KISSY_FIRST_3,
                APP_FACE_KISSY_FIRST_4,
                APP_FACE_KISSY_FIRST_5,
                // confident_first
                APP_FACE_CONFIDENT_FIRST_1,
                APP_FACE_CONFIDENT_FIRST_2,
                APP_FACE_CONFIDENT_FIRST_3,
                APP_FACE_CONFIDENT_FIRST_4,
                APP_FACE_CONFIDENT_FIRST_5,
                // sleepy_first
                APP_FACE_SLEEPY_FIRST_1,
                APP_FACE_SLEEPY_FIRST_2,
                APP_FACE_SLEEPY_FIRST_3,
                APP_FACE_SLEEPY_FIRST_4,
                APP_FACE_SLEEPY_FIRST_5,
                // silly_first
                APP_FACE_SILLY_FIRST_1,
                APP_FACE_SILLY_FIRST_2,
                APP_FACE_SILLY_FIRST_3,
                APP_FACE_SILLY_FIRST_4,
                APP_FACE_SILLY_FIRST_5,
                // confused_first
                APP_FACE_CONFUSED_FIRST_1,
                APP_FACE_CONFUSED_FIRST_2,
                APP_FACE_CONFUSED_FIRST_3,
                APP_FACE_CONFUSED_FIRST_4,
                APP_FACE_CONFUSED_FIRST_5

                // 以APP_FACE_开头的枚举值
        } App_Face_Emo_e;

        typedef enum
        {
                // 说话口型 - 中性（7个）
                MOUTH_SPEAK_NEU_1 = 0,
                MOUTH_SPEAK_NEU_2,
                MOUTH_SPEAK_NEU_3,
                MOUTH_SPEAK_NEU_4,
                MOUTH_SPEAK_NEU_5,
                MOUTH_SPEAK_NEU_6,
                MOUTH_SPEAK_NEU_7,

                // 说话口型 - 积极（7个）
                MOUTH_SPEAK_POS_1,
                MOUTH_SPEAK_POS_2,
                MOUTH_SPEAK_POS_3,
                MOUTH_SPEAK_POS_4,
                MOUTH_SPEAK_POS_5,
                MOUTH_SPEAK_POS_6,
                MOUTH_SPEAK_POS_7,

                // 说话口型 - 消极（7个）
                MOUTH_SPEAK_NEG_1,
                MOUTH_SPEAK_NEG_2,
                MOUTH_SPEAK_NEG_3,
                MOUTH_SPEAK_NEG_4,
                MOUTH_SPEAK_NEG_5,
                MOUTH_SPEAK_NEG_6,
                MOUTH_SPEAK_NEG_7,

                // 兼容保留：原MOUTH_STATE说话与吹口哨，保持在枚举后部，且名称不变
                MOUTH_STATE_A,
                MOUTH_STATE_O,
                MOUTH_STATE_E,
                MOUTH_STATE_I,
                MOUTH_STATE_U,
                MOUTH_STATE_V,
                MOUTH_STATE_OFF,
                // whistle-01
                MOUTH_STATE_WHISTLE_1,
                // whistle-02
                MOUTH_STATE_WHISTLE_2,
                //  whistle-03
                MOUTH_STATE_WHISTLE_3,
                //  whistle-04
                MOUTH_STATE_WHISTLE_4
        } Mouth_Shape_e;

        typedef struct
        {
                Mouth_Shape_e type;  // 嘴型类型
                float positions[16]; // 16个舵机位置
        } App_Face_Shape_t;

        typedef struct
        {
                App_Face_Emo_e type; // 表情类型
                float positions[30]; // 30个舵机位置
        } App_Face_Emo_t;

        extern const App_Face_Emo_t happy_emo_1;
        extern const App_Face_Emo_t happy_emo_2;
        extern const App_Face_Emo_t happy_emo_3;
        extern const App_Face_Emo_t happy_emo_4;
        extern const App_Face_Emo_t happy_emo_5;
        extern const App_Face_Emo_t happy_emo_6;
        extern const App_Face_Emo_t happy_emo_7;

        extern const App_Face_Emo_t angry_emo_1;
        extern const App_Face_Emo_t angry_emo_2;
        extern const App_Face_Emo_t angry_emo_3;
        extern const App_Face_Emo_t angry_emo_4;
        extern const App_Face_Emo_t angry_emo_5;

        extern const App_Face_Emo_t sad_emo_1;
        extern const App_Face_Emo_t sad_emo_2;
        extern const App_Face_Emo_t sad_emo_3;
        extern const App_Face_Emo_t sad_emo_4;
        extern const App_Face_Emo_t sad_emo_5;

        extern const App_Face_Emo_t funny_emo_1;
        extern const App_Face_Emo_t funny_emo_2;
        extern const App_Face_Emo_t funny_emo_3;
        extern const App_Face_Emo_t funny_emo_4;
        extern const App_Face_Emo_t funny_emo_5;

        extern const App_Face_Emo_t neutral_emo_1;
        extern const App_Face_Emo_t neutral_emo_2;
        extern const App_Face_Emo_t neutral_emo_3;
        extern const App_Face_Emo_t neutral_emo_4;
        extern const App_Face_Emo_t neutral_emo_5;

        extern const App_Face_Emo_t surprise_emo_1;
        extern const App_Face_Emo_t surprise_emo_2;
        extern const App_Face_Emo_t surprise_emo_3;
        extern const App_Face_Emo_t surprise_emo_4;
        extern const App_Face_Emo_t surprise_emo_5;

        extern const App_Face_Emo_t fear_emo_1;
        extern const App_Face_Emo_t fear_emo_2;
        extern const App_Face_Emo_t fear_emo_3;
        extern const App_Face_Emo_t fear_emo_4;
        extern const App_Face_Emo_t fear_emo_5;

        extern const App_Face_Emo_t despise_emo_1;
        extern const App_Face_Emo_t despise_emo_2;
        extern const App_Face_Emo_t despise_emo_3;
        extern const App_Face_Emo_t despise_emo_4;
        extern const App_Face_Emo_t despise_emo_5;

        extern const App_Face_Emo_t shame_emo_1;
        extern const App_Face_Emo_t shame_emo_2;
        extern const App_Face_Emo_t shame_emo_3;
        extern const App_Face_Emo_t shame_emo_4;
        extern const App_Face_Emo_t shame_emo_5;

        extern const App_Face_Emo_t anxiety_emo_1;
        extern const App_Face_Emo_t anxiety_emo_2;
        extern const App_Face_Emo_t anxiety_emo_3;
        extern const App_Face_Emo_t anxiety_emo_4;
        extern const App_Face_Emo_t anxiety_emo_5;

        extern const App_Face_Emo_t laughing_emo_1;
        extern const App_Face_Emo_t laughing_emo_2;
        extern const App_Face_Emo_t laughing_emo_3;

        extern const App_Face_Emo_t crying_emo_1;
        extern const App_Face_Emo_t crying_emo_2;
        extern const App_Face_Emo_t crying_emo_3;

        extern const App_Face_Emo_t loving_emo_1;
        extern const App_Face_Emo_t loving_emo_2;
        extern const App_Face_Emo_t loving_emo_3;

        extern const App_Face_Emo_t embarrassed_emo_1;
        extern const App_Face_Emo_t embarrassed_emo_2;
        extern const App_Face_Emo_t embarrassed_emo_3;

        extern const App_Face_Emo_t shocked_emo_1;
        extern const App_Face_Emo_t shocked_emo_2;
        extern const App_Face_Emo_t shocked_emo_3;

        extern const App_Face_Emo_t thinking_emo_1;
        extern const App_Face_Emo_t thinking_emo_2;
        extern const App_Face_Emo_t thinking_emo_3;

        // 增加为5个
        extern const App_Face_Emo_t winking_emo_1;
        extern const App_Face_Emo_t winking_emo_2;
        extern const App_Face_Emo_t winking_emo_3;
        extern const App_Face_Emo_t winking_emo_4;
        extern const App_Face_Emo_t winking_emo_5;

        extern const App_Face_Emo_t cool_emo_1;
        extern const App_Face_Emo_t cool_emo_2;
        extern const App_Face_Emo_t cool_emo_3;

        extern const App_Face_Emo_t relaxed_emo_1;
        extern const App_Face_Emo_t relaxed_emo_2;
        extern const App_Face_Emo_t relaxed_emo_3;

        extern const App_Face_Emo_t delicious_emo_1;
        extern const App_Face_Emo_t delicious_emo_2;
        extern const App_Face_Emo_t delicious_emo_3;

        extern const App_Face_Emo_t kissy_emo_1;
        extern const App_Face_Emo_t kissy_emo_2;
        extern const App_Face_Emo_t kissy_emo_3;

        extern const App_Face_Emo_t confident_emo_1;
        extern const App_Face_Emo_t confident_emo_2;
        extern const App_Face_Emo_t confident_emo_3;

        extern const App_Face_Emo_t sleepy_emo_1;
        extern const App_Face_Emo_t sleepy_emo_2;
        extern const App_Face_Emo_t sleepy_emo_3;

        extern const App_Face_Emo_t silly_emo_1;
        extern const App_Face_Emo_t silly_emo_2;
        extern const App_Face_Emo_t silly_emo_3;

        extern const App_Face_Emo_t confused_emo_1;
        extern const App_Face_Emo_t confused_emo_2;
        extern const App_Face_Emo_t confused_emo_3;

        // 过渡态表情数据结构体
        extern const App_Face_Emo_t happy_first_emo_1;
        extern const App_Face_Emo_t happy_first_emo_2;
        extern const App_Face_Emo_t happy_first_emo_3;
        extern const App_Face_Emo_t happy_first_emo_4;
        extern const App_Face_Emo_t happy_first_emo_5;
        extern const App_Face_Emo_t happy_first_emo_6;
        extern const App_Face_Emo_t happy_first_emo_7;

        extern const App_Face_Emo_t angry_first_emo_1;
        extern const App_Face_Emo_t angry_first_emo_2;
        extern const App_Face_Emo_t angry_first_emo_3;
        extern const App_Face_Emo_t angry_first_emo_4;
        extern const App_Face_Emo_t angry_first_emo_5;

        extern const App_Face_Emo_t sad_first_emo_1;
        extern const App_Face_Emo_t sad_first_emo_2;
        extern const App_Face_Emo_t sad_first_emo_3;
        extern const App_Face_Emo_t sad_first_emo_4;
        extern const App_Face_Emo_t sad_first_emo_5;

        extern const App_Face_Emo_t funny_first_emo_1;
        extern const App_Face_Emo_t funny_first_emo_2;
        extern const App_Face_Emo_t funny_first_emo_3;
        extern const App_Face_Emo_t funny_first_emo_4;
        extern const App_Face_Emo_t funny_first_emo_5;

        extern const App_Face_Emo_t neutral_first_emo_1;
        extern const App_Face_Emo_t neutral_first_emo_2;
        extern const App_Face_Emo_t neutral_first_emo_3;
        extern const App_Face_Emo_t neutral_first_emo_4;
        extern const App_Face_Emo_t neutral_first_emo_5;

        extern const App_Face_Emo_t surprise_first_emo_1;
        extern const App_Face_Emo_t surprise_first_emo_2;
        extern const App_Face_Emo_t surprise_first_emo_3;
        extern const App_Face_Emo_t surprise_first_emo_4;
        extern const App_Face_Emo_t surprise_first_emo_5;

        extern const App_Face_Emo_t fear_first_emo_1;
        extern const App_Face_Emo_t fear_first_emo_2;
        extern const App_Face_Emo_t fear_first_emo_3;
        extern const App_Face_Emo_t fear_first_emo_4;
        extern const App_Face_Emo_t fear_first_emo_5;

        extern const App_Face_Emo_t despise_first_emo_1;
        extern const App_Face_Emo_t despise_first_emo_2;
        extern const App_Face_Emo_t despise_first_emo_3;
        extern const App_Face_Emo_t despise_first_emo_4;
        extern const App_Face_Emo_t despise_first_emo_5;

        extern const App_Face_Emo_t shame_first_emo_1;
        extern const App_Face_Emo_t shame_first_emo_2;
        extern const App_Face_Emo_t shame_first_emo_3;
        extern const App_Face_Emo_t shame_first_emo_4;
        extern const App_Face_Emo_t shame_first_emo_5;

        extern const App_Face_Emo_t anxiety_first_emo_1;
        extern const App_Face_Emo_t anxiety_first_emo_2;
        extern const App_Face_Emo_t anxiety_first_emo_3;
        extern const App_Face_Emo_t anxiety_first_emo_4;
        extern const App_Face_Emo_t anxiety_first_emo_5;

        extern const App_Face_Emo_t laughing_first_emo_1;
        extern const App_Face_Emo_t laughing_first_emo_2;
        extern const App_Face_Emo_t laughing_first_emo_3;

        extern const App_Face_Emo_t crying_first_emo_1;
        extern const App_Face_Emo_t crying_first_emo_2;
        extern const App_Face_Emo_t crying_first_emo_3;

        extern const App_Face_Emo_t loving_first_emo_1;
        extern const App_Face_Emo_t loving_first_emo_2;
        extern const App_Face_Emo_t loving_first_emo_3;

        extern const App_Face_Emo_t embarrassed_first_emo_1;
        extern const App_Face_Emo_t embarrassed_first_emo_2;
        extern const App_Face_Emo_t embarrassed_first_emo_3;

        extern const App_Face_Emo_t shocked_first_emo_1;
        extern const App_Face_Emo_t shocked_first_emo_2;
        extern const App_Face_Emo_t shocked_first_emo_3;

        extern const App_Face_Emo_t thinking_first_emo_1;
        extern const App_Face_Emo_t thinking_first_emo_2;
        extern const App_Face_Emo_t thinking_first_emo_3;

        extern const App_Face_Emo_t winking_first_emo_1;
        extern const App_Face_Emo_t winking_first_emo_2;
        extern const App_Face_Emo_t winking_first_emo_3;
        extern const App_Face_Emo_t winking_first_emo_4;
        extern const App_Face_Emo_t winking_first_emo_5;

        extern const App_Face_Emo_t cool_first_emo_1;
        extern const App_Face_Emo_t cool_first_emo_2;
        extern const App_Face_Emo_t cool_first_emo_3;

        extern const App_Face_Emo_t relaxed_first_emo_1;
        extern const App_Face_Emo_t relaxed_first_emo_2;
        extern const App_Face_Emo_t relaxed_first_emo_3;

        extern const App_Face_Emo_t delicious_first_emo_1;
        extern const App_Face_Emo_t delicious_first_emo_2;
        extern const App_Face_Emo_t delicious_first_emo_3;

        extern const App_Face_Emo_t kissy_first_emo_1;
        extern const App_Face_Emo_t kissy_first_emo_2;
        extern const App_Face_Emo_t kissy_first_emo_3;

        extern const App_Face_Emo_t confident_first_emo_1;
        extern const App_Face_Emo_t confident_first_emo_2;
        extern const App_Face_Emo_t confident_first_emo_3;

        extern const App_Face_Emo_t sleepy_first_emo_1;
        extern const App_Face_Emo_t sleepy_first_emo_2;
        extern const App_Face_Emo_t sleepy_first_emo_3;

        extern const App_Face_Emo_t silly_first_emo_1;
        extern const App_Face_Emo_t silly_first_emo_2;
        extern const App_Face_Emo_t silly_first_emo_3;

        extern const App_Face_Emo_t confused_first_emo_1;
        extern const App_Face_Emo_t confused_first_emo_2;
        extern const App_Face_Emo_t confused_first_emo_3;

        extern const App_Face_Shape_t mouth_shape_neu_1;
        extern const App_Face_Shape_t mouth_shape_neu_2;
        extern const App_Face_Shape_t mouth_shape_neu_3;
        extern const App_Face_Shape_t mouth_shape_neu_4;
        extern const App_Face_Shape_t mouth_shape_neu_5;
        extern const App_Face_Shape_t mouth_shape_neu_6;
        extern const App_Face_Shape_t mouth_shape_neu_7;

        extern const App_Face_Shape_t mouth_shape_pos_1;
        extern const App_Face_Shape_t mouth_shape_pos_2;
        extern const App_Face_Shape_t mouth_shape_pos_3;
        extern const App_Face_Shape_t mouth_shape_pos_4;
        extern const App_Face_Shape_t mouth_shape_pos_5;
        extern const App_Face_Shape_t mouth_shape_pos_6;
        extern const App_Face_Shape_t mouth_shape_pos_7;

        extern const App_Face_Shape_t mouth_shape_neg_1;
        extern const App_Face_Shape_t mouth_shape_neg_2;
        extern const App_Face_Shape_t mouth_shape_neg_3;
        extern const App_Face_Shape_t mouth_shape_neg_4;
        extern const App_Face_Shape_t mouth_shape_neg_5;
        extern const App_Face_Shape_t mouth_shape_neg_6;
        extern const App_Face_Shape_t mouth_shape_neg_7;

        extern const App_Face_Shape_t mouth_shape_a;
        extern const App_Face_Shape_t mouth_shape_o;
        extern const App_Face_Shape_t mouth_shape_e;
        extern const App_Face_Shape_t mouth_shape_i;
        extern const App_Face_Shape_t mouth_shape_u;
        extern const App_Face_Shape_t mouth_shape_v;
        extern const App_Face_Shape_t mouth_shape_off;
        extern const App_Face_Shape_t mouth_shape_whistle_1;
        extern const App_Face_Shape_t mouth_shape_whistle_2;
        extern const App_Face_Shape_t mouth_shape_whistle_3;
        extern const App_Face_Shape_t mouth_shape_whistle_4;

        extern const uint16_t max_pos[30]; // 最大位置数组
        extern const uint16_t min_pos[30]; // 最小位置数组

#ifdef __cplusplus
}
#endif

#endif /* __APP_FACE_DATA_H__ */
