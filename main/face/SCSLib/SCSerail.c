/*
 * SCServo.c
 * ���ض��Ӳ���ӿڲ����
 * ����: 2024.12.2
 * ����: txl
 */
#include <stdint.h>

#include <driver/uart.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

uint8_t wBuf[128];
uint8_t wLen = 0;

void ftUart_Send(uint8_t *nDat, int nLen);
int ftUart_Read(uint8_t *nDat, int nLen);
void ftBus_Delay(void);

// FT�������ָ��ͺ���
void ftUart_Send(uint8_t *nDat, int nLen)
{
	uart_write_bytes(3, nDat, nLen); // 发送数据到UART3
}

// FT�������ָ��Ӧ����պ���
int ftUart_Read(uint8_t *nDat, int nLen)
{
	if (-1 == uart_read_bytes(3, nDat, nLen, pdMS_TO_TICKS(100)))
	{
		return 0;
	}
	else
	{
		return nLen;
	}
}

// FT��������л���ʱ��ʱ�����10us
void ftBus_Delay(void)
{
	vTaskDelay(pdMS_TO_TICKS(1)); // 1ms
}

// UART �������ݽӿ�
int readSCS(unsigned char *nDat, int nLen)
{
	return ftUart_Read(nDat, nLen);
}

// UART �������ݽӿ�
int writeSCS(unsigned char *nDat, int nLen)
{
	while (nLen--)
	{
		if (wLen < sizeof(wBuf))
		{
			wBuf[wLen] = *nDat;
			wLen++;
			nDat++;
		}
	}
	return wLen;
}

// ���ջ�����ˢ��
void rFlushSCS()
{
	ftBus_Delay();
}

// ���ͻ�����ˢ��
void wFlushSCS()
{
	if (wLen)
	{
		ftUart_Send(wBuf, wLen);
		wLen = 0;
	}
}
