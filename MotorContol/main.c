/*
 * MotorContol.c
 *
 * Created: 2024-08-16 오후 11:47:04
 * Author : MC
 */

// 1425 -> 85 Sec
//  1260 -> 75 Sec
// 20250727  DIP switch 1,2,3,4   1.nc 2.nc 3.nc 4. only srat sensor 2 channer
// 20250729  motor driver start time 5 sec -> 1.5 sec
//           error driver start time 5 sec
//

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <util/delay.h>

#define DEBOUNCE_DELAY 50 // 디바운스 딜레이 시간 (단위: ms)
#define TIMEOUT 75		  // 75 Sec

void timer0_init(void);
uint8_t read_input(void);
uint32_t millis();
void InputSwitch_PD3();
void InputSwitch_PD3_PD4();
void TimeOut();
void TimeOut2();

volatile uint16_t timer_overflow_count = 0;
volatile uint8_t T_AC_Cnt = 0;
volatile uint8_t T_AC_Cnt1 = 0;

volatile uint32_t timer_millis = 0;

uint8_t switchBuffer[5] = {0};
uint8_t switchBuf[3][6] = {0};

uint8_t PrePD3 = 1;
uint8_t PrePD4 = 1;
uint8_t PrePD1 = 1;

uint32_t lastDebounceTime = 0;

uint8_t F_MoterBi = 0;
uint8_t F_MoterBi_T3 = 0;

volatile uint8_t FSpeed = 0;
volatile uint8_t time_delay = 0;
uint16_t T_timeOut = 0;
uint16_t T_timeOut1 = 0;
uint16_t time_delay_motor = 0;

uint8_t timeOutcheckA = 0;
uint8_t timeOutcheckB = 0;
uint8_t timeOutCNT = 0;
uint8_t T_timeoutPD4 = 0;
uint8_t T_timeoutPDDD = 0;

uint8_t SpeedInput = 0;
uint8_t MoterEn = 0;
uint8_t MoterEn_Timer = 0;
uint8_t eeprom_en = 0;
uint16_t save_1 = 0x0002;
uint8_t startTimer = 0;
uint8_t flg_sw4 = 0;
uint8_t moter_en = 0;

int main(void)
{
	/* Insert system clock initialization code here (sysclk_init()). */

	DDRB &= ~(1 << PB0);
	DDRD &= ~(1 << PD1);
	DDRD &= ~((1 << PD3) | ~(1 << PD4));
	DDRD &= ~((1 << PD5) | (1 << PD6) | (1 << PD7));
	DDRC |= (1 << PC3);

	DDRB |= (1 << PB1) | (1 << PB2);

	// 외부 인터럽트 설정
	// INT0 (PD2) low level에서 인터럽트 발생
	// MCUCR &= ~((1 << ISC01) | (1 << ISC00)); // ISC01=0, ISC00=0 -> Low level
	MCUCR |= (1 << ISC01) | (1 << ISC00); // ISC01=1, ISC00=1 -> 상승 엣지
	// 인터럽트 활성화
	GICR |= (1 << INT0);

	timer0_init();

	// PORTB |=(1 << PB1);
	PORTB &= ~(1 << PB2);
	PORTC |= (1 << PC3);

	_delay_ms(10);

	while (1)
	{
		F_MoterBi = eeprom_read_byte((uint8_t *)save_1); // read the byte in location 23

		F_MoterBi = F_MoterBi & 0x03;

		if (F_MoterBi >= 0x03)
		{
			F_MoterBi = 0;
			eeprom_write_byte((uint8_t *)save_1, F_MoterBi); //  write the byte 64 to location 23 of the EEPROM
		}
		if (F_MoterBi == 0)
		{
			F_MoterBi_T3 = 0;
			break;
		}
		else if (F_MoterBi == 1)
		{
			F_MoterBi_T3 = 1;
			break;
		}
	}

	time_delay = 5;
	timeOutCNT = 3;
	T_timeOut = TIMEOUT; // 초기 타이머
	T_AC_Cnt = 1;
	while (1)
	{

		switch (read_input())
		{

		case 0x02:

			InputSwitch_PD3_PD4();
			TimeOut();
			timeOutcheckB = 0;
			if (timer_overflow_count >= 5)
			{
				timer_overflow_count = 0;
				PORTC ^= (1 << PC3);
			}
			break;

		default:
			T_AC_Cnt = 0;
			F_MoterBi = 0;
			F_MoterBi_T3 = 0;
			// TimeOut2();
			timeOutcheckB = 0;
			timeOutcheckA = 0;
			PORTC |= (1 << PC3);

			break;
		}

		if ((moter_en) || (MoterEn_Timer))
		{

			if ((time_delay == 0))
			{
				switch (T_AC_Cnt)
				{
				case 0x00: // full motor Stop
					PORTB &= ~(1 << PB1);
					PORTB &= ~(1 << PB2);
					break;

				case 0x01: // moter start
					T_AC_Cnt = 0x02;
					PORTB &= ~(1 << PB1);
					PORTB &= ~(1 << PB2);
					time_delay_motor = 1;
					break;

				case 0x02: // 2sec active motor

					if (time_delay_motor == 0)
					{
						if (F_MoterBi == 1)
						{
							PORTB |= (1 << PB1);
							PORTB &= ~(1 << PB2);
						}
						else
						{
							PORTB &= ~(1 << PB1);
							PORTB |= (1 << PB2);
						}
					}

					break;

				default:
					PORTB &= ~(1 << PB1);
					PORTB &= ~(1 << PB2);
					T_AC_Cnt = 0;
					break;
				}
			}
			else
			{
				PORTB &= ~(1 << PB1);
				PORTB &= ~(1 << PB2);
			}
		}
		else
		{
			PORTB &= ~(1 << PB1);
			PORTB &= ~(1 << PB2);
		}

		if (eeprom_en)
		{

			{
				eeprom_write_byte((uint8_t *)save_1, F_MoterBi); //  write the byte 64 to location 23 of the EEPROM
				// eeprom_write_byte( (uint8_t *)save_1+1, T_timeoutPD4); //  write the byte 64 to location 23 of the EEPROM
				eeprom_en = 0;
			}
		}
	}
	/* Insert application code here, after the board has been initialized. */
}

uint8_t read_input(void)
{
	uint8_t input_value = 0;

	// PD5 상태 읽기
	if (!(PIND & (1 << PD5)))
	{
		input_value |= (1 << 1);
	}
	else
	{
		input_value &= ~(1 << 1);
	}

	// PD6 상태 읽기
	if (!(PIND & (1 << PD6)))
	{
		input_value |= (1 << 0);
	}
	else
	{
		input_value &= ~(1 << 0);
	}

	// PD7 상태 읽기
	if (!(PIND & (1 << PD7)))
	{
		SpeedInput |= (1 << 1);
	}
	else
	{
		SpeedInput &= ~(1 << 1);
	}
	// PB0 상태 읽기
	if (!(PINB & (1 << PB0)))
	{
		input_value |= (1 << 2);
	}
	else
	{
		input_value &= ~(1 << 2);
	}

	return input_value;
}

uint8_t F_Switch_PD1 = 0;
uint8_t F_Switch_PD3 = 0;
uint8_t F_Switch_PD4 = 0;
uint8_t cntPD4 = 0;

void InputSwitch_PD3_PD4()
{

	switchBuf[0][cntPD4] = !(PIND & (1 << PD3));
	switchBuf[1][cntPD4] = !(PIND & (1 << PD4));
	switchBuf[2][cntPD4] = !(PIND & (1 << PD1));
	cntPD4++;
	if (cntPD4 > 0)
		cntPD4 = 0;

	if ((switchBuf[0][0] == 0))
		F_Switch_PD3 = 1;
	else
		F_Switch_PD3 = 0;

	if ((switchBuf[1][0] == 0))
		F_Switch_PD4 = 1;
	else
		F_Switch_PD4 = 0;

	if ((switchBuf[2][0] == 0))
		F_Switch_PD1 = 1;
	else
		F_Switch_PD1 = 0;

	if ((timeOutCNT == 0) && (T_timeoutPDDD == 0))
	{
		if (F_Switch_PD3 != PrePD3)
		{
			if (!F_Switch_PD3)
			{
				if ((F_MoterBi_T3 == 1))
				{
					if (T_timeoutPD4)
					{
						F_MoterBi = 1;
						time_delay = 10;
						T_timeOut = TIMEOUT;
						T_AC_Cnt = 1;
						F_MoterBi_T3 = 0;
						eeprom_en = 1;
						T_timeoutPD4 = 0;
						T_timeoutPDDD = 5;
						MoterEn_Timer = 60;
					}
					else
					{
						F_MoterBi = 0;
						time_delay = 10;
						T_timeOut = TIMEOUT;
						T_AC_Cnt = 1;
						F_MoterBi_T3 = 0;
						eeprom_en = 1;
						T_timeoutPD4 = 5;
						MoterEn_Timer = 60;
					}
				}
				else
				{
					F_MoterBi = 1;
					time_delay = 40;
					T_timeOut = TIMEOUT;
					T_AC_Cnt = 1;
					F_MoterBi_T3 = 1;
					eeprom_en = 1;
					T_timeoutPD4 = 0;
					T_timeoutPDDD = 10;
					MoterEn_Timer = 100;
				}
			}
			else
			{
			}

			PrePD3 = F_Switch_PD3;
		}
	}
	if ((timeOutCNT == 0) && (T_timeoutPDDD == 0))
	{
		if (F_Switch_PD4 != PrePD4)
		{
			if (!F_Switch_PD4)
			{

				if ((F_MoterBi_T3 == 0))
				{
					if (T_timeoutPD4)
					{
						F_MoterBi = 0;
						time_delay = 10;
						T_timeOut = TIMEOUT;
						T_AC_Cnt = 1;
						F_MoterBi_T3 = 1;
						eeprom_en = 1;
						T_timeoutPD4 = 0;
						T_timeoutPDDD = 5;
						MoterEn_Timer = 60;
					}
					else
					{
						F_MoterBi = 1;
						time_delay = 10;
						T_timeOut = TIMEOUT;
						T_AC_Cnt = 1;
						F_MoterBi_T3 = 1;
						eeprom_en = 1;
						T_timeoutPD4 = 5;
						MoterEn_Timer = 60;
					}
				}
				else
				{
					F_MoterBi = 0;
					time_delay = 40;
					T_timeOut = TIMEOUT;
					T_AC_Cnt = 1;
					F_MoterBi_T3 = 0;
					eeprom_en = 1;
					T_timeoutPD4 = 0;
					T_timeoutPDDD = 10;
					MoterEn_Timer = 100;
				}
			}
			else
			{
			}

			PrePD4 = F_Switch_PD4;
		}
	}

	if (F_Switch_PD1 != PrePD1)
	{
		if (!F_Switch_PD1)
		{
			moter_en = 1;
			// F_MoterBi = 0;
			// time_delay = 40;
			T_timeOut = TIMEOUT;

			if (MoterEn_Timer)
			{
				T_AC_Cnt = 0x02;
			}
			else
			{
				T_AC_Cnt = 1;
			}

			// T_AC_Cnt = 1;
			// F_MoterBi_T3 = 0;
			// eeprom_en = 1;
			// T_timeoutPD4 = 0;
			// T_timeoutPDDD = 10;
		}
		else
		{
			moter_en = 0;
		}

		PrePD1 = F_Switch_PD1;
	}
}

void TimeOut()
{
	if (T_timeOut == 0)
	{
		T_timeOut = 0;
		time_delay = 0; // 지연 시간 설정
		// F_MoterBi = !F_MoterBi; // F_MoterBi 값을 토글
		timeOutCNT = 0;
		T_AC_Cnt = 0;
	}
}

uint32_t millis()
{
	uint32_t millis_copy;

	cli(); // 인터럽트 비활성화 (원자적 접근을 위해)
	millis_copy = timer_millis;
	sei(); // 인터럽트 활성화

	return millis_copy;
}

// 타이머0 초기화 함수
void timer0_init(void)
{
	// 타이머0 클럭을 설정 (분주율 64)
	TCCR0 = (1 << CS01) | (1 << CS00);

	// 타이머0 오버플로우 인터럽트 활성화
	TIMSK |= (1 << TOIE0);

	// 전역 인터럽트 활성화
	sei();

	// 타이머0 초기값 설정 (195)
	TCNT0 = 6; // 239;
}

// 타이머0 오버플로우 인터럽트 서비스 루틴
uint8_t time_1ms = 0;
uint8_t time_10ms = 0;
uint8_t time_100ms = 0;

ISR(TIMER0_OVF_vect)
{
	// 타이머0 초기값 설정 (195)
	TCNT0 = 6;

	// 타이머 오버플로우 카운터 증가
	timer_millis++;
	time_1ms++;
	if (time_1ms >= 10)
	{
		time_1ms = 0;
		time_10ms++;
	}
	if (time_10ms >= 10) // 100ms
	{
		time_10ms = 0;
		time_100ms++;
		timer_overflow_count++;

		if (MoterEn_Timer)
			MoterEn_Timer--;

		if (time_delay)
			time_delay--;
	}
	if (time_100ms >= 10) // 1sec
	{
		time_100ms = 0;
		if (time_delay_motor)
		{
			time_delay_motor--;
		}
		if (T_timeoutPDDD)
			T_timeoutPDDD--;

		if (T_timeoutPD4)
			T_timeoutPD4--;

		if (T_timeOut)
			T_timeOut--;
		if (T_timeOut1)
			T_timeOut1--;

		if (startTimer)
			startTimer--;

		if (timeOutCNT)
			timeOutCNT--;
	}
}
