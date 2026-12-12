#include "DmxReceiver.h"
enum DmxReceiveState : uint8_t {
  DMX_WAIT_FOR_BREAK = 0,
  DMX_WAIT_FOR_START_CODE,
  DMX_WAIT_FOR_CHANNEL_1,
  DMX_IGNORE_REST_OF_FRAME
};
static volatile DmxReceiveState dmxReceiveState = DMX_WAIT_FOR_BREAK;
volatile uint8_t dmxLatestChannel1 = 0U;
volatile uint32_t dmxValueSequence = 0U;
volatile uint32_t dmxFrameCount = 0U;
volatile uint32_t dmxBreakCount = 0U;
volatile uint32_t dmxErrorCount = 0U;
/* ----------------------------- DMX receiver ------------------------------ */
/* USART3 is configured directly and polled from the 50 kHz priority timer.
 * No USART3 interrupt is enabled, so this cannot collide with STM32duino's
 * HardwareSerial interrupt handlers. Each DMX byte lasts 44 us; a 20 us poll
 * interval reads it before the following slot arrives. */
void initializeDmxReceiver(void) {
  pinMode(PB11, INPUT);
  __HAL_RCC_USART3_CLK_ENABLE();
  USART3->CR1 = 0U;
  USART3->CR2 = 0U;
  USART3->CR3 = 0U;
  const uint32_t peripheralClock = HAL_RCC_GetPCLK1Freq();
  USART3->BRR = (peripheralClock + (DMX_BAUD / 2U)) / DMX_BAUD;
  /* STOP=10 means two stop bits on STM32F1. Receiver only; no UART IRQ. */
  USART3->CR2 = USART_CR2_STOP_1;
  USART3->CR1 = USART_CR1_RE | USART_CR1_UE;
  /* Clear any stale status/data after enabling the peripheral. */
  volatile uint32_t discard = USART3->SR;
  discard = USART3->DR;
  (void)discard;
}
void serviceDmxReceiverInTimerISR(void) {
  const uint32_t status = USART3->SR;
  const uint32_t relevant = USART_SR_RXNE | USART_SR_FE | USART_SR_NE |
                            USART_SR_ORE | USART_SR_PE;
  if ((status & relevant) == 0U) {
    return;
  }
  /* Reading SR followed by DR clears RXNE and the STM32F1 UART errors. */
  const uint8_t received = (uint8_t)USART3->DR;
  if ((status & USART_SR_FE) != 0U) {
    /* A DMX break is much longer than one UART character and arrives as a
     * framing error. Repeated FE events during one long break are harmless. */
    dmxReceiveState = DMX_WAIT_FOR_START_CODE;
    ++dmxBreakCount;
    return;
  }
  if ((status & (USART_SR_NE | USART_SR_ORE | USART_SR_PE)) != 0U) {
    dmxReceiveState = DMX_WAIT_FOR_BREAK;
    ++dmxErrorCount;
    return;
  }
  if ((status & USART_SR_RXNE) == 0U) {
    return;
  }
  switch (dmxReceiveState) {
    case DMX_WAIT_FOR_START_CODE:
      if (received == 0U) {
        dmxReceiveState = DMX_WAIT_FOR_CHANNEL_1;
      } else {
        dmxReceiveState = DMX_IGNORE_REST_OF_FRAME;
      }
      break;
    case DMX_WAIT_FOR_CHANNEL_1:
      dmxLatestChannel1 = received;
      ++dmxValueSequence;
      ++dmxFrameCount;
      dmxReceiveState = DMX_IGNORE_REST_OF_FRAME;
      break;
    case DMX_WAIT_FOR_BREAK:
    case DMX_IGNORE_REST_OF_FRAME:
    default:
      break;
  }
}
