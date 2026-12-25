/* Known PROM coefficients make D1 = 2^21 + 160 * mbar at 20 C. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../Components/Device/Src/MS5837.c"

uint32_t now;
static uint32_t absolute;
static uint8_t convert;
static uint32_t invalid_adc;
/* Read back from this board, including CRC in the high nibble of word 0. */
static uint16_t calibration[7] = {0x9001,29362,25911,17388,16371,27471,26318};
static unsigned prom_reads;
void BSP_SI2C_BusRecover(BSP_SI2C_Bus_e bus) { (void)bus; }
bool BSP_SI2C_SendBytes(BSP_SI2C_Bus_e bus,uint8_t addr,const uint8_t *data,uint16_t n)
{
    (void)bus; (void)addr; (void)n;
    convert = data[0];
    return true;
}
bool BSP_SI2C_ReadRegs(BSP_SI2C_Bus_e bus,uint8_t addr,uint8_t cmd,uint8_t *b,uint16_t n)
{
    (void)bus; (void)addr; (void)cmd; (void)n;
    if (cmd >= 0xa0) {
        unsigned index = (cmd - 0xa0)/2;
        ++prom_reads;
        if (index >= 7 || n != 2) return false;
        b[0] = calibration[index] >> 8;
        b[1] = calibration[index];
        return true;
    }
    uint32_t raw = convert == MS5837_CMD_D1 ? 2097152u + 160u * absolute : 8388608u;
    if (invalid_adc) raw=invalid_adc;
    b[0] = raw >> 16; b[1] = raw >> 8; b[2] = raw;
    return true;
}
#define EXPECT(x) do { if (!(x)) { printf("pressure line %d: %s\n",__LINE__,#x); return 1; } } while(0)
int main(void)
{
    calibration[1] ^= 1;
    EXPECT(!MS5837_Init());
    calibration[1] ^= 1;
    prom_reads = 0;
    EXPECT(MS5837_Init() && prom_reads == 7);
    memset(s_prom,0,sizeof(s_prom));
    s_prom[1]=32768; s_prom[2]=16384; s_prom[5]=32768;
    MS5837_Data_t sample;
    absolute=1209;
    if (SURFACE_REFERENCE_MBAR == 0) {
        for(int i=0;i<12;i++) EXPECT(MS5837_Poll(&sample)==MS5837_WAIT_SURFACE);
        EXPECT(g_dbg_surface_state==3);
        absolute=1013;
        EXPECT(!MS5837_Read(&sample));
        absolute=1023;
        EXPECT(!MS5837_Read(&sample));
        absolute=1013;
        for(int i=0;i<3;i++) EXPECT(!MS5837_Read(&sample));
        invalid_adc = 0xffffff;
        EXPECT(MS5837_Poll(&sample)==MS5837_IO_ERROR);
        invalid_adc = 0;
        for(int i=0;i<3;i++) EXPECT(MS5837_Poll(&sample)==MS5837_WAIT_SURFACE);
        EXPECT(MS5837_Read(&sample) && fabsf(sample.depth_m) < 0.001f);
        absolute=1209;
    }
    EXPECT(MS5837_Read(&sample) && fabsf(sample.depth_m-2.0f) < 0.01f);
    absolute=1111;
    EXPECT(MS5837_Read(&sample) && fabsf(sample.depth_m-1.0f) < 0.01f);
    invalid_adc=0xffffff;
    EXPECT(MS5837_Poll(&sample)==MS5837_IO_ERROR);
    invalid_adc=0;
    EXPECT(MS5837_Init());
    memset(s_prom,0,sizeof(s_prom));
    s_prom[1]=32768; s_prom[2]=16384; s_prom[5]=32768;
    absolute=1023;
    EXPECT(MS5837_Read(&sample) && fabsf(sample.depth_m-0.102f) < 0.001f);
    printf("PASS: MS5837 reference %g mbar\n",(double)SURFACE_REFERENCE_MBAR);
    return 0;
}
