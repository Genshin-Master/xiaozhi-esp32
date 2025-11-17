#include "board.h"

extern "C" int board_get_face_uart_num(void)
{
    return Board::GetInstance().GetFaceUartNum();
}
