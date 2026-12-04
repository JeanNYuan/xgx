static void raw_block(const char *text)
{
    while (*text)
    {
        *block_rx=(uint8_t)*text++;
        block_uart.RxState=HAL_UART_STATE_READY;
        BlockVision_RxCplt(&block_uart);
        poll(); /* Do not turn an oversized line into an unrelated ring overflow. */
    }
}
int main(void)
{
    initialize();
    ControlMode_StartBootAuto();
    uint32_t frames=block_vision.frames;
    char noise[101];memset(noise,'x',100);noise[100]=0;
    raw_block(noise);
    raw_block("$P,1,1,B,0,0,0,1,2\n");
    assert(block_vision.frames==frames); /* valid suffix was discarded */
    raw_block("$P,1,1,B,0,0,0,1,2\n");
    assert(block_vision.frames==frames+1); /* next line recovers */
    frames=block_vision.frames;
    raw_block("$P,4294967296,1,B,0,0,0,1,2\n");
    assert(block_vision.frames==frames);
    /* Stop ownership is unchanged by malformed traffic. */
    assert(ControlMode_Select(CONTROL_MANUAL,0,0)==1);
    uint32_t commands=motion_commands;
    for(unsigned i=0;i<20;i++){step(20);raw_block("$P,1,1,B,20,20,0,0,2\n");}
    assert(motion_commands==commands&&control_mode.mode==CONTROL_MANUAL);
    puts("PASS: oversized frame suffix rejected, numeric/session overflow rejected, next line recovery, no manual-mode motion");
}
