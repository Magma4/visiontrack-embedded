"""Syntax check using register stubs, then build a native C logic harness.

This is NOT a mikroC compile or electrical/peripheral simulation.
Only mikroC ISR annotations, TFT sbit declarations, and main() are adapted.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def translated():
    source = (ROOT / 'firmware/main.c').read_text()
    source = re.sub(r'#define ENABLE_TFT\s+1', '#define ENABLE_TFT 0', source)
    source = re.sub(r'\s+iv\s+IVT_INT_\w+\s+ics\s+ICS_AUTO', '', source)
    source = source.replace('void main()', 'void firmware_main()')
    registers = sorted(set(re.findall(
        r'\b(?:RCC|GPIO[A-E]|AFIO|ADC1|EXTI|NVIC|TIM[2-5]|USART2)_[A-Za-z0-9_]+\b',
        source,
    )))
    prefix = '\n'.join('volatile unsigned int ' + name + ';' for name in registers)
    return prefix + '\nvoid Delay_ms(unsigned long value) { (void)value; }\n' + source


def syntax_check():
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'firmware_stub.c'
        path.write_text(translated())
        subprocess.run(
            ['clang', '-target', 'armv7m-none-eabi', '-std=c99',
             '-Wall', '-Wextra', '-Werror', '-fsyntax-only', str(path)],
            check=True,
        )


HARNESS = r'''
void host_feed(unsigned char value)
{
    USART2_SR = 0x20;
    USART2_DR = value;
    UartReceive_ISR();
    USART2_SR = 0x80;
    processUART();
}
int host_tx()
{
    int value;
    if(txTail == txHead) return -1;
    value = (unsigned char)txQueue[txTail];
    txTail = (txTail + 1U) & 255U;
    return value;
}
void host_emit()
{
    lastTelemetryTick = systemTicks - 20UL;
    updateTelemetry();
}
void host_reset()
{
    systemTicks = 100; stoppedTick = 0; heartbeat = 0;
    emergencyStop = 0; emergencyEvent = 0; trackingActive = 0; hostArmed = 0;
    faultCode = 0; faultEvent = 0; calibrationToken = 0;
    panPosition = tiltPosition = 0; previousPan = previousTilt = 0;
    centerPan = centerTilt = 0; spanPan = spanTilt = 0; marginPan = marginTilt = 0;
    signPan = signTilt = 1;
    TIM2_CNT = TIM3_CNT = 0; TIM4_CCR1 = TIM4_CCR2 = 0;
    GPIOB_IDR = EXTI_PR = 0; USART2_SR = 0x80;
    rxIndex = rxOverflow = uartRxFault = 0;
    uartRxHead = uartRxTail = txHead = txTail = 0;
    commandSequence = completedSequence = 0;
}
'''


def build_harness(directory):
    path = Path(directory) / 'firmware_host.c'
    path.write_text(translated() + HARNESS)
    library = Path(directory) / 'firmware_host.so'
    subprocess.run(
        ['clang', '-std=c99', '-shared', '-fPIC', '-O0', str(path), '-o', str(library)],
        check=True,
    )
    return library


if __name__ == '__main__':
    syntax_check()
    print('PASS: ARM-target C syntax with register stubs (not mikroC compilation)')
