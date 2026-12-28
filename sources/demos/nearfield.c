// nearfield_rx4.c
//
// 4x4 MIMO coherent near-field phasor (digital down-converter).
// Cycles the four TX antennas in TDM, flushes analog switching transients,
// and plots bistatic RX/TX phasors. Monostatic paths (rx == tx) are blanked
// to avoid LNA saturation and skip 25% of the DDC inner loop.
//
// Build:
//   gcc nearfield_rx4.c -O3 -o quadrf-nearfield -lSDL2 -lm -lpthread
//
// Run:
//   ./quadrf-nearfield [--periodic | --nco | --inject-stall | --check | --self-test] [--keep-going] [--headless] [--span]

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <math.h>
#include <string.h>
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <time.h>
#include <SDL2/SDL.h>

#include "fpga_csi.h"

#ifndef DSI_IOC_MAGIC
#define DSI_IOC_MAGIC 'D'
#endif
struct dsi_fb_info {
    uint64_t fb_bytes;
    uint32_t fb_count;
    uint32_t head;
    uint32_t tail;
    int32_t queued;
    uint32_t _pad;
};
#ifndef DSI_IOC_GET_FB_INFO
#define DSI_IOC_GET_FB_INFO _IOR(DSI_IOC_MAGIC, 0x10, struct dsi_fb_info)
#endif
#ifndef DSI_IOC_QUEUE_NEXT
#define DSI_IOC_QUEUE_NEXT _IO(DSI_IOC_MAGIC, 0x11)
#endif

#define MAX2850_REG_ADDR 0x42
#define MAX2851_REG_ADDR 0x43
#define RF_FREQ_MHZ      5800.0
#define RX_GAIN_WORD     30
#define TX_GAIN_WORD     20 

// Config 
#define RX_DEVICE "/dev/csi_stream0"
#define TX_DEVICE "/dev/dsi_stream0"
#define DPI_HZ (350000000.0 / 3.0)  // RP1 PLL_VIDEO / 3
#define CYCLES 9803ULL
#define PAIR_COUNT (TX_PAYLOAD_BYTES/4ULL)
#define NCO_STEP 749
static bool use_nco;
static double ddc_hz;
#define NUM_CHANNELS 4
#define BYTES_PER_FRAME 8 

// Four-channel RX samples/second per antenna.
#define EXACT_RX_RATE (((65536.0 / 76714.0) * 175000000.0) / 4.0)
#define TX_PAYLOAD_BYTES 3317760

// DSP State Machine Settings
#define FLUSH_SAMPLES       8192         // ~0.22 ms analog settling at 37.4 Msps
#define INTEGRATION_SAMPLES (65536 * 4)  // ~7.0 ms integration (~35 Hz 4-TX cycle)
#define EMA_ALPHA           0.2f  

#define WIN_W 800
#define WIN_H 800

// Thread Synchronization
static _Atomic int g_running = 1;
static int worker_result=EXIT_FAILURE;
static pthread_mutex_t g_phasor_mutex = PTHREAD_MUTEX_INITIALIZER;
static float g_phasor_i[NUM_CHANNELS][NUM_CHANNELS] = {0}; // [RX][TX]
static float g_phasor_q[NUM_CHANNELS][NUM_CHANNELS] = {0};

// --- Fast DDS Look-Up Table (LUT) ---
#define LUT_BITS 16
#define LUT_SIZE (1 << LUT_BITS)
static float cos_lut[LUT_SIZE];
static float sin_lut[LUT_SIZE];
static int8_t cos_i8[LUT_SIZE];
static int8_t sin_i8[LUT_SIZE];

void init_luts() {
    for (int i = 0; i < LUT_SIZE; i++) {
        double angle = (2.0 * M_PI * i) / LUT_SIZE;
        double c = cos(angle);
        double s = sin(angle);
        cos_lut[i] = (float)c;
        sin_lut[i] = (float)s;
        cos_i8[i] = (int8_t)lround(127.0 * c);
        sin_i8[i] = (int8_t)lround(127.0 * s);
    }
}

static int jtag_write_u16(int fd, uint8_t addr, uint16_t value) {
    struct csi_jtag_reg r = { .addr = addr, .value = value };
    for (int i = 0; i < 100; i++) {
        if (ioctl(fd, CSI_IOC_JTAG_REG_WRITE, &r) == 0) return 0;
        if (errno == EINTR) continue;
        if (errno != EBUSY) break;
        usleep(1000);
    }
    int err=errno;
    fprintf(stderr,"JTAG write 0x%02X=0x%04X failed (%d) %s\n",addr,value,err,strerror(err));
    errno=err;
    return -1;
}

static int jtag_read_u16(int fd, uint8_t addr, uint16_t *out_value) {
    if (!out_value) return -1;
    struct csi_jtag_reg r = { .addr = addr, .value = 0 };
    for (int i = 0; i < 100; i++) {
        if (ioctl(fd, CSI_IOC_JTAG_REG_READ, &r) == 0) {
            *out_value = r.value;
            return 0;
        }
        if (errno == EINTR) continue;
        if (errno != EBUSY) break;
        usleep(1000);
    }
    int err=errno;
    fprintf(stderr,"JTAG read 0x%02X failed (%d) %s\n",addr,err,strerror(err));
    errno=err;
    return -1;
}

static int jtag_acquire_lease(int fd) {
    for (int i=0;i<1000;i++) {
        if (!g_running) {errno=EINTR;return -1;}
        if (ioctl(fd, CSI_IOC_JTAG_ACQUIRE_LEASE) == 0) return 0;
        if (errno == ENOTTY) return 0;
        if (errno != EBUSY) return -1;
        usleep(1000);
    }
    errno=ETIMEDOUT;return -1;
}

static int signature(int fd,const char *stage) {
    uint16_t value;
    if (jtag_read_u16(fd,0x02,&value)) return -1;
    fprintf(stderr,"%s 0x02=0x%04X (expect 0x1234)\n",stage,value);
    if (value!=0x1234) { errno=EPROTO; return -1; }
    return 0;
}

static int attach_checked(int fd) {
    for (int n=0;n<2;n++) {
        if (ioctl(fd,CSI_IOC_JTAG_SETUP)<0) { perror("JTAG setup"); return -1; }
        if (!signature(fd,"JTAG preflight") && !signature(fd,"JTAG repeat")) return 0;
        if (n==0) {
            fprintf(stderr,"Retrying JTAG attachment once before configuration\n");
            if (ioctl(fd,CSI_IOC_JTAG_RELEASE)<0) { perror("JTAG detach");return -1; }
            usleep(20000);
        }
    }
    fprintf(stderr,"Invalid FPGA signature. Check loaded image, DSI clock and JTAG. No radio setup attempted.\n");
    return -1;
}

static int snapshot(int fd,const char *stage) {
    static const uint8_t regs[]={2,0x23,0x25,0x26,0x27,0x28,0x33,0x34,0x35,0x37,
                                0x3b,0x3c,0x3d,0x3e,0x3f,0x54,0x6a};
    uint16_t v;
    int bad=0;
    fprintf(stderr,"%s ",stage);
    for (unsigned i=0;i<sizeof(regs);i++) {
        if (jtag_read_u16(fd,regs[i],&v)) return -1;
        fprintf(stderr,"%02X=%04X ",regs[i],v);
        if (i==0 && v!=0x1234) bad=1;
    }
    fprintf(stderr,"\n");
    return bad?-1:0;
}

static int check_only(void) {
    int fd=open(RX_DEVICE,O_RDWR|O_NONBLOCK),rc=1;
    if (fd<0) {perror("CSI open");return 1;}
    if (jtag_acquire_lease(fd)) {perror("JTAG lease");close(fd);return 1;}
    if (!attach_checked(fd)) {
        rc=0;
        for (int i=0;i<3;i++) {
            if (snapshot(fd,"check")) {rc=1;break;}
            if(i<2) usleep(100000);
        }
    }
    ioctl(fd,CSI_IOC_JTAG_RELEASE_LEASE);
    close(fd);
    return rc;
}

static int verify_reg(int fd,uint8_t addr,uint16_t mask,uint16_t want) {
    uint16_t v;
    if (jtag_read_u16(fd,addr,&v)) return -1;
    if ((v&mask)!=want) {
        fprintf(stderr,"Configuration mismatch 0x%02X=0x%04X mask=0x%04X expected=0x%04X\n",addr,v,mask,want);
        return -1;
    }
    return 0;
}

static int spi_word(int fd, uint8_t fpga_addr, uint16_t main_reg, uint16_t data10) {
    uint16_t w = (uint16_t)(((main_reg & 0x3Fu) << 10) | (data10 & 0x3FFu));
    return jtag_write_u16(fd, fpga_addr, w);
}

static int set_lo_mhz(int fd, uint8_t spi_addr, double mhz) {
    double ratio = mhz / 80.0;
    long long idiv = (long long)floor(ratio);
    long long fdiv = llround((ratio - (double)idiv) * (double)(1u << 20));
    if (fdiv == (1LL << 20)) {
        idiv++;
        fdiv = 0;
    }
    uint16_t w15 = (uint16_t)((15u << 10) | (1u << 9) | ((unsigned)idiv & 0x7Fu));
    uint16_t w16 = (uint16_t)((16u << 10) | (((unsigned)fdiv >> 10) & 0x3FFu));
    uint16_t w17 = (uint16_t)((17u << 10) | ((unsigned)fdiv & 0x3FFu));
    // Main19 VAS_MODE (D6) = auto, same templates as quadrf-jtag --init.
    // rf-vision / PhaseGaze can leave the VCO pinned to another sub-band;
    // then the LO never gets here (lock detect 0, phasors ~60 dB down).
    if (spi_word(fd, spi_addr, 19, spi_addr == MAX2851_REG_ADDR ? 0x0DF : 0x05F) < 0) return -1;
    if (jtag_write_u16(fd, spi_addr, w15) < 0) return -1;
    if (jtag_write_u16(fd, spi_addr, w16) < 0) return -1;
    if (jtag_write_u16(fd, spi_addr, w17) < 0) return -1;
    // MAX2851 Main2 LNA_BAND[1:0] at D[6:5]; 11 = 5.8-5.9 GHz
    if (spi_addr == MAX2851_REG_ADDR)
        return spi_word(fd, spi_addr, 2, 0x1E0);
    return 0;
}

// MAX2850 Main0: MODE=TX (011), 40 MHz BW, one E_TX bit. FPGA 0x02 is the DSI channel mask.
static void switch_tx_antenna(int fd, int tx_idx) {
    uint16_t mask = (uint16_t)(1u << tx_idx);
    uint16_t reg0 = 0x00E | (uint16_t)(mask << 5);
    if (spi_word(fd, MAX2850_REG_ADDR, 0, reg0) < 0)
        perror("[!] MAX2850 SPI Write Failed");
    if (jtag_write_u16(fd, 0x02, mask) < 0)
        perror("[!] FPGA Mask Write Failed");
}

// Same sequence as quadrf-jtag --tx off / max2850_set_idle. Without this, a
// control-page stop (SIGTERM) leaves MODE=TX and PA bias on.
static void radio_tx_standby(int fd)
{
    uint16_t reg0 = 0x00E;
    reg0 &= (uint16_t)~(0x7u << 2);
    reg0 |= (uint16_t)(1u << 1);
    if (spi_word(fd, MAX2850_REG_ADDR, 0, reg0) < 0)
        perror("[!] MAX2850 standby failed");
    if (jtag_write_u16(fd, 0x23, 0x0001) < 0)
        perror("[!] FPGA TX path disable failed");
    if (spi_word(fd, MAX2850_REG_ADDR, 10, 0x0000) < 0)
        perror("[!] MAX2850 PA bias off failed");
    if (jtag_write_u16(fd, 0x02, 0x0000) < 0)
        perror("[!] FPGA TX mask clear failed");
}

static void request_stop(int sig)
{
    (void)sig;
    g_running = 0;
}

// 4-channel interleave, analog TX, both LOs at RF_FREQ_MHZ. Hold the JTAG lease
// for the whole run so TDM antenna switches are not interrupted.
// Leave the write-only 0x5F control as configured by quadrf-jtag.
// Disable adaptive steering and clear stale phases for the TDM measurement.
static int fixed_phases(int fd) {
    uint16_t mode;
    if (jtag_read_u16(fd,0x2e,&mode) ||
        jtag_write_u16(fd,0x2e,mode & 0xfff0) ||
        jtag_write_u16(fd,0x2a,0) || jtag_write_u16(fd,0x2b,0) ||
        jtag_write_u16(fd,0x6d,1)) return -1;
    usleep(1000);
    return verify_reg(fd,0x2e,15,0) || verify_reg(fd,0x2a,65535,0) ||
           verify_reg(fd,0x2b,65535,0) || verify_reg(fd,0x6d,1,1);
}

static int setup_radio(int fd) {
    int failed = 0;



    if (jtag_write_u16(fd, 0x25, 0x0001) < 0) {
        perror("[!] FPGA interleave enable failed");
        failed++;
    }
    // TDM uses the common TX stream, independent of four-channel RX.
    uint16_t v;
    if (jtag_write_u16(fd,0x28,0) || jtag_write_u16(fd,0x27,6) ||
        fixed_phases(fd) ||
        jtag_read_u16(fd,0x26,&v) ||
        (use_nco && jtag_write_u16(fd,0x2f,NCO_STEP)) ||
        jtag_write_u16(fd,0x26,(v&4)|(use_nco?1:0))) return -1;

    if (verify_reg(fd,0x25,1,1) || verify_reg(fd,0x27,63,6) ||
        verify_reg(fd,0x28,1,0) || verify_reg(fd,0x26,3,use_nco?1:0)) return -1;

    // MAX2851: all four RX channels, MODE=RX, 40 MHz analog, LO + LNA band
    if (spi_word(fd, MAX2851_REG_ADDR, 6, 0x3FF) < 0) {
        perror("[!] MAX2851 RX enable failed");
        failed++;
    }
    if (spi_word(fd, MAX2851_REG_ADDR, 0, 0x00A) < 0) {
        perror("[!] MAX2851 MODE=RX failed");
        failed++;
    }
    if (set_lo_mhz(fd, MAX2851_REG_ADDR, RF_FREQ_MHZ) < 0) {
        perror("[!] MAX2851 LO failed");
        failed++;
    }
    if (jtag_write_u16(fd, 0x6A, RX_GAIN_WORD) < 0)
        perror("[!] FPGA RX gain failed");

    if (verify_reg(fd,0x6a,255,RX_GAIN_WORD)) return -1;

    // Analog TX path, PA bias, TX phase follows zeroed RX phases, LO + gain
    if (jtag_write_u16(fd, 0x23, 0x0000) < 0) {
        perror("[!] FPGA TX path enable failed");
        failed++;
    }
    if (spi_word(fd, MAX2850_REG_ADDR, 10, 0x0001) < 0)
        perror("[!] MAX2850 PA bias failed");

    if (set_lo_mhz(fd, MAX2850_REG_ADDR, RF_FREQ_MHZ) < 0) {
        perror("[!] MAX2850 LO failed");
        failed++;
    }
    if (spi_word(fd, MAX2850_REG_ADDR, 9, (uint16_t)((TX_GAIN_WORD << 4) | 0xFu)) < 0)
        perror("[!] MAX2850 TX gain failed");

    // Polarization RHCP, 4-ch interleave last so later SPI traffic cannot clobber 0x25
    jtag_write_u16(fd, 0x24, 0x0001);
    if (jtag_write_u16(fd, 0x25, 0x0001) < 0)
        perror("[!] FPGA interleave restrobe failed");

    switch_tx_antenna(fd, 0);

    // VAS + PLL settle, then force DOUT = lock detect before sampling it
    spi_word(fd, MAX2851_REG_ADDR, 14, 0x160);
    spi_word(fd, MAX2850_REG_ADDR, 14, 0x160);
    usleep(20000);

    uint16_t r25 = 0, r23 = 0, r6a = 0, rx_dout = 0, tx_dout = 0;
    if (jtag_read_u16(fd,0x25,&r25) || jtag_read_u16(fd,0x23,&r23) ||
        jtag_read_u16(fd,0x6a,&r6a) || jtag_read_u16(fd,MAX2851_REG_ADDR,&rx_dout) ||
        jtag_read_u16(fd,MAX2850_REG_ADDR,&tx_dout)) return -1;

    fprintf(stderr,
            "radio: %.0f MHz, 0x25=%u 0x23=%u 0x6A=%u, RX DOUT=0x%04X TX DOUT=0x%04X\n",
            RF_FREQ_MHZ, r25, r23, r6a, rx_dout, tx_dout);
    fflush(stderr);
    if (r25!=1 || r23!=0 || r6a!=RX_GAIN_WORD) {
        fprintf(stderr,"Radio configuration did not persist\n");
        snapshot(fd,"radio mismatch"); return -1;
    }
    return failed ? -1 : 0;
}

// A repeated scanout is phase-continuous only at integer frame harmonics.
// This mode targets the 1056 x 1083 RP1 configuration in the reported log.
static int8_t *make_frame(void) {
    int8_t *p = malloc(TX_PAYLOAD_BYTES);
    if (!p) return NULL;
    for (uint64_t n=0; n<PAIR_COUNT; ++n) {
        unsigned k = ((n * CYCLES % PAIR_COUNT) * LUT_SIZE) / PAIR_COUNT;
        p[4*n] = p[4*n+2] = cos_i8[k];
        p[4*n+1] = p[4*n+3] = sin_i8[k];
    }
    return p;
}

static long panel_value(const char *key) {
    char path[160];
    snprintf(path,sizeof(path),"/sys/class/misc/dsi_stream0/%s",key);
    FILE *f=fopen(path,"r");
    if (!f) return -1;
    long v;
    int ok=fscanf(f,"%ld",&v);
    fclose(f);
    return ok==1?v:-1;
}

#define FRAME_S (1056.0*1083.0/DPI_HZ)
#define STREAM_HZ 1000000.0
static bool periodic, inject;
static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return t.tv_sec+t.tv_nsec*1e-9;
}

// One retained CS8 pair per two wire words. Only commit the DDS state
// when QUEUE_NEXT succeeds. Dropped deadlines must stay visible on RX.
static uint64_t fill_stream(int8_t *p, uint64_t phase) {
    const uint64_t step=(uint64_t)llroundl(0x1p64L*STREAM_HZ*FRAME_S/PAIR_COUNT);
    for (size_t i=0;i<PAIR_COUNT;++i) {
        unsigned k=phase>>(64-LUT_BITS);
        p[4*i]=p[4*i+2]=cos_i8[k];
        p[4*i+1]=p[4*i+3]=sin_i8[k];
        phase+=step;
    }
    return phase;
}

// Observe TX0/RX1 after the existing DDC. No extra register writes.
// Adjacent block correlation: unambiguous within +/- Fs/(2*QRF_PROBE_BLOCK).
#define QRF_PROBE_BLOCK 128
struct short_probe {double last_i,last_q,pi,pq,amp,re,im,weight; int n;};
static void short_update(struct short_probe *s,double i,double q){
    double x=i-s->last_i,y=q-s->last_q;
    if(s->n){
        s->re+=s->pi*x+s->pq*y;
        s->im+=s->pi*y-s->pq*x;
        s->weight+=hypot(s->pi,s->pq)*hypot(x,y);
    }
    s->amp+=hypot(x,y);
    s->last_i=i;s->last_q=q;s->pi=x;s->pq=y;s->n++;
}
static double short_hz(const struct short_probe *s){
    return atan2(s->im,s->re)*EXACT_RX_RATE/(2*M_PI*QRF_PROBE_BLOCK);
}
static void short_report(const struct short_probe *s){
    fprintf(stderr,"SHORT t=%.3f TX0/RX1 short_mag=%.5f long_mag=%.5f df=%+.2f Hz consistency=%.4f\n",
        now_s(),s->amp/(s->n*QRF_PROBE_BLOCK),hypot(s->last_i,s->last_q)/(s->n*QRF_PROBE_BLOCK),
        short_hz(s),s->weight>0?hypot(s->re,s->im)/s->weight:0.);
}

struct producer { int fd; bool failed; atomic_bool started; };
static void *produce(void *arg) {
    struct producer *tx=arg;
    int fd=tx->fd;
    struct dsi_fb_info info={0};
    int8_t *map=MAP_FAILED;
    size_t len=0;
    if (ioctl(fd,DSI_IOC_GET_FB_INFO,&info) || info.fb_count<2 ||
        info.fb_bytes!=TX_PAYLOAD_BYTES || info.queued!=0) goto fail;
    const uint32_t buffers=info.fb_count;
    len=(size_t)buffers*TX_PAYLOAD_BYTES;
    map=mmap(NULL,len,PROT_READ|PROT_WRITE,MAP_SHARED,fd,0);
    if (map==MAP_FAILED) goto fail;
    struct pollfd p={.fd=fd,.events=POLLOUT};
    uint64_t phase=0;
    unsigned long frames=0, slow=0, gaps=0, empty=0, stalls=0, retries=0;
    double last=0, maxgap=0, maxfill=0, start=now_s(), report=start;
    long first_flip=panel_value("frames_flipped");
    unsigned long prev_frames=0;
    while (g_running) {
        int rc=poll(&p,1,100);
        if (rc<0 && errno==EINTR) continue;
        if (rc<0 || (p.revents&(POLLERR|POLLHUP|POLLNVAL))) goto fail;
        if (!rc) {
            if (now_s()-(last?last:start)>1.0) {errno=ETIMEDOUT;goto fail;}
            continue;
        }
        if (ioctl(fd,DSI_IOC_GET_FB_INFO,&info) || info.head>=buffers ||
            info.fb_count!=buffers || info.fb_bytes!=TX_PAYLOAD_BYTES) goto fail;
        const double begin=now_s();
        const int depth=info.queued;
        double empty_since=depth==0?begin:0;
        if (inject && frames==200) {
            inject=false;
            fprintf(stderr,"TX t=%.3f injecting one 45 ms producer pause\n",begin);
            while (now_s()-begin<0.045 && g_running) {
                usleep(500);
                if (!empty_since) {
                    if (ioctl(fd,DSI_IOC_GET_FB_INFO,&info)) goto fail;
                    if (!info.queued) empty_since=now_s();
                }
            }
        }
        const double fill_start=now_s();
        uint64_t next=fill_stream(map+(size_t)info.head*TX_PAYLOAD_BYTES,phase);
        const double fill=now_s()-fill_start;
        if (ioctl(fd,DSI_IOC_GET_FB_INFO,&info)) goto fail;
        const double before=now_s();
        if (!g_running) break;
        if (ioctl(fd,DSI_IOC_QUEUE_NEXT)) {
            if (errno==EAGAIN || errno==EINTR) {
                if (now_s()-(last?last:start)>1.0) goto fail;
                retries++; continue;
            }
            goto fail;
        }
        const double t=now_s(), gap=last?t-last:0;
        phase=next;
        ++frames;
        atomic_store(&tx->started,true);
        if (fill>maxfill) maxfill=fill;
        if (fill>FRAME_S) slow++;
        if (gap>maxgap) maxgap=gap;
        if (frames>3 && !info.queued) empty++;
        // With one producer, once observed empty the queue remains
        // empty until submission. This measures software starvation only.
        if (frames>3 && empty_since && before-empty_since>=FRAME_S) stalls++;
        if (frames>3 && gap>1.5*FRAME_S) {
            gaps++;
            if (gaps<=8 || gaps%64==0)
                fprintf(stderr,"TX gap t=%.3f frame=%lu gap=%.3f ms fill=%.3f ms queue=%d->%d\n",
                        t,frames,gap*1e3,fill*1e3,depth,info.queued);
        }
        last=t;
        if (t-report>=1.0) {
            long flipped=panel_value("frames_flipped");
            fprintf(stderr,"TX t=%.3f submit=%.2f fps total=%lu flips=%ld maxGap=%.3f ms maxFill=%.3f ms slow=%lu gaps=%lu empty=%lu emptyPeriod=%lu retries=%lu\n",
                    t,(frames-prev_frames)/(t-report),frames,
                    flipped<0||first_flip<0?-1:flipped-first_flip,
                    1000*maxgap,1000*maxfill,slow,gaps,empty,stalls,retries);
            report=t;prev_frames=frames;maxgap=maxfill=0;
        }
    }
    fprintf(stderr,"TX final frames=%lu slow=%lu gaps=%lu empty=%lu emptyPeriod=%lu retries=%lu\n",
            frames,slow,gaps,empty,stalls,retries);
    munmap(map,len);
    return NULL;
fail:
    fprintf(stderr,"DSI streaming failed, check geometry and queue state (%s)\n",strerror(errno));
    if (map!=MAP_FAILED) munmap(map,len);
    tx->failed=true;
    g_running=0;
    return NULL;
}

static int present(int fd, const int8_t *data) {
    long flips=panel_value("frames_flipped");
    if (flips<0) return -1;
    struct pollfd p={.fd=fd,.events=POLLOUT};
    if (poll(&p,1,500)<=0 || !(p.revents&POLLOUT) ||
        write(fd,data,TX_PAYLOAD_BYTES)!=TX_PAYLOAD_BYTES) return -1;
    for (int i=0;i<100;i++) {
        usleep(5000);
        if (panel_value("frames_flipped")>flips && panel_value("queued")==0)
            return 0;
    }
    return -1;
}

static int start_panel(int *fd, int8_t **buf) {
    long pclk=panel_value("pixel_clock_khz");
    if (panel_value("htotal")!=1056 || panel_value("vtotal")!=1083 ||
        (pclk!=116666 && pclk!=116667)) {
        fprintf(stderr,"Expected Next four-lane panel, HT=1056 VT=1083 DPI=116666 kHz\n");
        return -1;
    }
    *fd=open(TX_DEVICE,O_RDWR|O_NONBLOCK);
    if (*fd<0) { perror("DSI open (stop other TX applications)"); return -1; }
    struct dsi_fb_info info={0};
    if (ioctl(*fd,DSI_IOC_GET_FB_INFO,&info)<0 ||
        info.fb_bytes!=TX_PAYLOAD_BYTES || info.queued!=0) return -1;
    *buf=periodic?make_frame():calloc(1,TX_PAYLOAD_BYTES);
    if (!*buf) return -1;
    return periodic?present(*fd,*buf):0;
}

// Only restart a faulted or persistently unprimed FIFO. No resets during DDC.
static int ensure_fifo(int fd) {
    if (snapshot(fd,"FIFO entry")) return -1;
    for (int pass=0;pass<2;pass++) {
        for (int n=0;n<40;n++) {
            uint16_t s,m;
            if (jtag_read_u16(fd,0x3d,&s)||jtag_read_u16(fd,0x28,&m)) return -1;
            if (m&1) {fprintf(stderr,"Unexpected four-channel TX mode\n"); return -1;}
            if ((s&1)||(m&256)) {
                fprintf(stderr,"TX sticky fault: under=%u over=%u\n",s&1,(m>>8)&1);
                break;
            }
            if (s&128) return signature(fd,"FIFO ready");
            if (n==39) fprintf(stderr,"TX did not prime in 200 ms\n");
            usleep(5000);
        }
        if (snapshot(fd,pass?"FIFO retry failed":"FIFO before reset") ||
            verify_reg(fd,0x27,63,6) || verify_reg(fd,0x25,1,1)) return -1;
        if (!pass) {
            fprintf(stderr,"Restarting TX FIFO once via 0x54\n");
            if (jtag_write_u16(fd,0x54,1)) return -1;
            usleep(20000);
        }
    }
    return -1;
}

static void health(int fd) {
    struct csi_stats st={0};
    uint16_t miss=0,mode=0,status=0,count=0;
    if (ioctl(fd,CSI_IOC_GET_STATS,&st)==0)
        fprintf(stderr,"CSI frames=%u hwovf=%llu ringloss=%llu ",
            st.frame_count,(unsigned long long)st.overflows,(unsigned long long)st.overflows_ring);
    else fprintf(stderr,"CSI stats unavailable ");
    if (!jtag_read_u16(fd,0x4e,&miss)&&!jtag_read_u16(fd,0x28,&mode)&&
        !jtag_read_u16(fd,0x3d,&status)&&!jtag_read_u16(fd,0x37,&count))
        fprintf(stderr,"handoff=%u TXfifo=%u status=%02x overflow=%u\n",
                miss,count,status,(mode>>8)&1);
    else fprintf(stderr,"JTAG stats unavailable\n");
}

// CSI_IOC_GET_EVENTS is separate from GET_STATS. Older installed headers
// may lack its declaration, and older drivers can return ENOTTY.
#ifndef CSI_IOC_GET_EVENTS
struct nf_events { uint64_t irq_fs,irq_fe,irq_both,inferred_fe,recoveries,no_buffer,inactive_irqs; };
#define CSI_IOC_GET_EVENTS _IOR(CSI_IOC_MAGIC,0x07,struct nf_events)
typedef struct nf_events event_record;
#else
typedef struct csi_event_stats event_record;
#endif

static bool keep_going,headless,span_limit;
static unsigned epoch;
static uint32_t occupancy(const struct csi_ring_info *r) {
    return r->head>=r->tail ? r->head-r->tail : r->ring_size-(r->tail-r->head);
}
struct monitor {
    struct csi_stats base;
    event_record events;
    bool have_events;
    uint32_t peak;
    double last, worst, maxbusy;
    unsigned losses;
};

static int reset_monitor(int fd,struct monitor *m) {
    m->have_events=ioctl(fd,CSI_IOC_GET_EVENTS,&m->events)==0;
    if (ioctl(fd,CSI_IOC_GET_STATS,&m->base)<0) {perror("CSI baseline");return -1;}
    m->last=now_s();m->peak=0;m->worst=m->maxbusy=0;
    return 0;
}
static int detect_loss(int fd,struct monitor *m,const struct csi_ring_info *r) {
    struct csi_stats st;
    if (ioctl(fd,CSI_IOC_GET_STATS,&st)<0) {perror("CSI stats");return -1;}
    if (st.overflows==m->base.overflows && st.overflows_ring==m->base.overflows_ring) return 0;
    event_record e={0};
    bool have=m->have_events && !ioctl(fd,CSI_IOC_GET_EVENTS,&e);
    double stamp=now_s();
    fprintf(stderr,"CSI LOSS t=%.6f event=%u frames=+%u ringloss=+%llu hwovf=+%llu used=%u/%u peak=%u span=%u maxReadGap=%.3fms maxHold=%.3fms\n",
        stamp,++m->losses,st.frame_count-m->base.frame_count,
        (unsigned long long)(st.overflows_ring-m->base.overflows_ring),
        (unsigned long long)(st.overflows-m->base.overflows),occupancy(r),r->ring_size,m->peak,
        r->span_bytes,1000*m->worst,1000*m->maxbusy);
    if (have) {
#define EVDELTA(k) ((unsigned long long)(e.k-m->events.k))
        fprintf(stderr,"CSI EVENTS no_buffer=+%llu recoveries=+%llu inferred_fe=+%llu inactive=+%llu FS=+%llu FE=+%llu both=+%llu\n",
                EVDELTA(no_buffer),EVDELTA(recoveries),EVDELTA(inferred_fe),EVDELTA(inactive_irqs),
                EVDELTA(irq_fs),EVDELTA(irq_fe),EVDELTA(irq_both));
#undef EVDELTA
    } else fprintf(stderr,"CSI EVENTS unavailable on this driver\n");
    return 1;
}

// RX owns both descriptors and joins the streaming producer before cleanup.
void* rx_thread_func(void* arg) {
    (void)arg;
    int fd_rx=open(RX_DEVICE,O_RDWR|O_NONBLOCK), txfd=-1;
    int8_t *buf=NULL;
    struct csi_ring_info ri;
    void *ring=MAP_FAILED;
    size_t map_len=0;
    pthread_t producer;
    struct producer tx={0};
    bool launched=false;
    bool leased=false,configured=false,have_step=false;
    uint16_t saved_step=0;
    if (fd_rx<0) { perror("RX open"); goto done; }
    if (ioctl(fd_rx,CSI_IOC_GET_RING_INFO,&ri)<0 || !ri.ring_size) goto done;
    map_len=ri.ring_size;
    ring=mmap(NULL,map_len,PROT_READ,MAP_SHARED,fd_rx,0);
    if (ring==MAP_FAILED) goto done;
    if (jtag_acquire_lease(fd_rx)) {perror("JTAG lease");goto done;}
    leased=true;
    if (attach_checked(fd_rx) || snapshot(fd_rx,"before DSI")) goto done;
    if (!use_nco && start_panel(&txfd,&buf)) {
        fprintf(stderr,"Could not initialize DSI\n"); goto done;
    }
    if (!periodic && !use_nco) {
        tx.fd=txfd;
        atomic_init(&tx.started,false);
        if (pthread_create(&producer,NULL,produce,&tx)) {
            fprintf(stderr,"Cannot create DSI producer\n"); goto done;
        }
        launched=true;
        double limit=now_s()+1;
        while (g_running && !atomic_load(&tx.started) && now_s()<limit) usleep(1000);
        if (!g_running || !atomic_load(&tx.started)) goto done;
    }
    if (use_nco) {
        if (jtag_read_u16(fd_rx,0x2f,&saved_step)) goto done;
        have_step=true;
    }
    if (snapshot(fd_rx,"before radio")) {fprintf(stderr,"JTAG invalid before radio setup\n");goto done;}
    configured=true;
    if (setup_radio(fd_rx)) {
        fprintf(stderr,"Radio setup failed before FIFO check\n");
        snapshot(fd_rx,"setup failure"); goto done;
    }
    if (!use_nco && ensure_fifo(fd_rx)) {
        fprintf(stderr,"TX FIFO check failed after radio setup\n"); goto done;
    }
    // Ignore startup backlog and count losses relative to the first report.
    usleep(25000);
    health(fd_rx);
    worker_result=EXIT_SUCCESS;
    if (ioctl(fd_rx, CSI_IOC_GET_RING_INFO, &ri) != 0) {
        perror("initial ring"); worker_result=EXIT_FAILURE; goto done;
    } else {
        uint32_t stale = (ri.head >= ri.tail) ? (ri.head - ri.tail)
                                              : (ri.ring_size - (ri.tail - ri.head));
        if (stale > 0 && ioctl(fd_rx, CSI_IOC_CONSUME_BYTES, &stale)<0) {
            perror("initial consume"); worker_result=EXIT_FAILURE; goto done;
        }
    }


    struct pollfd pfd_rx = { .fd = fd_rx, .events = POLLIN };
    
    double scale_64 = 18446744073709551616.0; 
    uint64_t phase_step = (uint64_t)((ddc_hz / EXACT_RX_RATE) * scale_64);
    uint64_t phase_acc = 0;
    struct short_probe probe={0};
    
    // TDM State Machine Variables
    int current_tx = 0;
    bool is_flushing = true;
    uint32_t flush_count = 0;
    uint32_t flush_target = FLUSH_SAMPLES; // Dynamic target
    int sample_count = 0;
    float acc_i[NUM_CHANNELS] = {0};
    float acc_q[NUM_CHANNELS] = {0};
    
    float local_phasor_i[NUM_CHANNELS][NUM_CHANNELS] = {0};
    float local_phasor_q[NUM_CHANNELS][NUM_CHANNELS] = {0};

    switch_tx_antenna(fd_rx, current_tx);

    uint64_t frames_seen = 0;
    bool logged_progress = false;
    bool logged_rms = false;
    int idle_polls = 0;
    float mid_i[4]={0},mid_q[4]={0};
    unsigned visits=0;
    double prev_angle=0;
    bool prev_good=false;
    unsigned jumps=0;
    uint32_t max_used=0;
    struct monitor mon={0};
    if (!ri.span_bytes || ri.span_bytes%BYTES_PER_FRAME || ri.span_bytes>=ri.ring_size ||
        reset_monitor(fd_rx,&mon)) {
        fprintf(stderr,"Invalid CSI geometry or no statistics\n");worker_result=EXIT_FAILURE;goto done;
    }
    fprintf(stderr,"CSI baseline ringloss=%llu hwovf=%llu events=%s ring=%u span=%u usable=%u spans (%.2f ms)\n",
        (unsigned long long)mon.base.overflows_ring,(unsigned long long)mon.base.overflows,
        mon.have_events?"yes":"no",ri.ring_size,ri.span_bytes,(ri.ring_size-1)/ri.span_bytes,
        ((ri.ring_size-1)/ri.span_bytes)*ri.span_bytes*1000.0/(EXACT_RX_RATE*BYTES_PER_FRAME));

    while (g_running) {
        int pr = poll(&pfd_rx, 1, 10);
        if (pr <= 0) {
            idle_polls++;
            if (idle_polls == 50) {
                struct csi_stats st;
                struct csi_ring_info ri2;
                memset(&st, 0, sizeof(st));
                memset(&ri2, 0, sizeof(ri2));
                ioctl(fd_rx, CSI_IOC_GET_STATS, &st);
                ioctl(fd_rx, CSI_IOC_GET_RING_INFO, &ri2);
                fprintf(stderr,
                        "rx: no CSI data after 500 ms, head=%u tail=%u size=%u dma_bytes=%llu frames=%u ovf=%llu\n",
                        ri2.head, ri2.tail, ri2.ring_size,
                        (unsigned long long)st.dma_bytes, st.frame_count,
                        (unsigned long long)st.overflows);
                fflush(stderr);
            }
            continue;
        }
        idle_polls = 0;
        if (ioctl(fd_rx,CSI_IOC_GET_RING_INFO,&ri)<0) {
            perror("CSI ring");worker_result=EXIT_FAILURE;break;
        } else {
                uint32_t tail=ri.tail,used=occupancy(&ri);
                double read_at=now_s();
                mon.worst=fmax(mon.worst,read_at-mon.last);
                mon.last=read_at;
                if (used>mon.peak) mon.peak=used;
                if (used>max_used) max_used=used;
                int loss=detect_loss(fd_rx,&mon,&ri);
                if (loss<0) {worker_result=EXIT_FAILURE;break;}
                if (loss) {
                    health(fd_rx);
                    if (!keep_going) {worker_result=EXIT_FAILURE;break;}
                    // No exact position/timestamp is supplied for a missing span.
                    // Never combine measurements across the gap or infer DDS phase.
                    pthread_mutex_lock(&g_phasor_mutex);
                    ++epoch;
                    memset(g_phasor_i,0,sizeof g_phasor_i);memset(g_phasor_q,0,sizeof g_phasor_q);
                    pthread_mutex_unlock(&g_phasor_mutex);
                    memset(local_phasor_i,0,sizeof local_phasor_i);
                    memset(local_phasor_q,0,sizeof local_phasor_q);
                    memset(acc_i,0,sizeof acc_i);memset(acc_q,0,sizeof acc_q);
                    current_tx=0;switch_tx_antenna(fd_rx,0);
                    flush_count=0;flush_target=FLUSH_SAMPLES;is_flushing=true;
                    phase_acc=0;sample_count=0;prev_good=false;max_used=0;
                    if (ioctl(fd_rx,CSI_IOC_GET_RING_INFO,&ri)<0) {
                        perror("CSI resync");worker_result=EXIT_FAILURE;break;
                    }
                    uint32_t discard=occupancy(&ri);
                    if ((discard && ioctl(fd_rx,CSI_IOC_CONSUME_BYTES,&discard)<0) ||
                        reset_monitor(fd_rx,&mon)) {worker_result=EXIT_FAILURE;break;}
                    fprintf(stderr,"New RX phase baseline %u, discarded %u bytes, calibration cleared\n",epoch,discard);
                    continue;
                }
                uint32_t bytes_to_process=used-(used%BYTES_PER_FRAME);
                if (span_limit && bytes_to_process>ri.span_bytes) bytes_to_process=ri.span_bytes;
                if (bytes_to_process > 0) {
                    uint32_t frames = bytes_to_process / BYTES_PER_FRAME;
                    uint32_t frames_contig = (tail + bytes_to_process > ri.ring_size) ? 
                                             ((ri.ring_size - tail) / BYTES_PER_FRAME) : frames;

                    const int8_t *src = (const int8_t*)ring + tail;

                    if (!logged_rms) {
                        double acc_abs = 0.0;
                        uint32_t nrms = frames_contig < 256 ? frames_contig : 256;
                        for (uint32_t n = 0; n < nrms; n++) {
                            for (int b = 0; b < BYTES_PER_FRAME; b++)
                                acc_abs += fabs((double)src[n * BYTES_PER_FRAME + b]);
                        }
                        fprintf(stderr, "rx: first-chunk mean|cs8|=%.1f over %u frames\n",
                                acc_abs / (double)(nrms * BYTES_PER_FRAME), nrms);
                        fflush(stderr);
                        logged_rms = true;
                    }

                    frames_seen += frames_contig;
                    if (!logged_progress && frames_seen >= 1000) {
                        fprintf(stderr, "rx: ring used=%u frames_seen=%llu flush=%d/%u sample=%d\n",
                                used, (unsigned long long)frames_seen, is_flushing,
                                flush_target, sample_count);
                        fflush(stderr);
                        logged_progress = true;
                    }
                    
                    for (uint32_t n = 0; n < frames_contig; n++) {
                        uint32_t phase_32 = (uint32_t)(phase_acc >> 32);
                        uint32_t idx = phase_32 >> (32 - LUT_BITS);
                        float ref_c = cos_lut[idx];
                        float ref_s = sin_lut[idx];

                        if (!is_flushing) {
                            for (int ch = 0; ch < NUM_CHANNELS; ch++) {
                                // Skip monostatic self-coupling (saves 25% CPU overhead in inner loop)
                                if (ch == current_tx) continue;

                                float rx_i = (float)src[n * BYTES_PER_FRAME + ch * 2 + 0] / 127.0f;
                                float rx_q = (float)src[n * BYTES_PER_FRAME + ch * 2 + 1] / 127.0f;
                                acc_i[ch] += (rx_i * ref_c + rx_q * ref_s);
                                acc_q[ch] += (rx_q * ref_c - rx_i * ref_s);
                            }
                            sample_count++;
                            if (current_tx==0 && sample_count%QRF_PROBE_BLOCK==0) {
                                if(sample_count==QRF_PROBE_BLOCK) probe=(struct short_probe){0};
                                short_update(&probe,acc_i[1],acc_q[1]);
                            }
                            if (sample_count==INTEGRATION_SAMPLES/2 && current_tx==0) {
                                memcpy(mid_i,acc_i,sizeof(mid_i));
                                memcpy(mid_q,acc_q,sizeof(mid_q));
                            }
                            
                            if (sample_count >= INTEGRATION_SAMPLES) {
                                if (current_tx==0) {
                                    visits++;
                                    double angle=atan2(acc_q[1],acc_i[1])*180/M_PI;
                                    bool good=hypot(acc_q[1],acc_i[1])>0.002*INTEGRATION_SAMPLES;
                                    double delta=remainder(angle-prev_angle,360.0);
                                    if (good && prev_good && fabs(delta)>45) {
                                        jumps++;
                                        if (jumps<=10 || jumps%64==0)
                                            fprintf(stderr,"RX jump t=%.3f TX0/RX1 delta=%+.1f deg jumps=%u\n",now_s(),delta,jumps);
                                    }
                                    prev_good=good;
                                    prev_angle=angle;
                                }
                                if (current_tx==0 && (visits<=4 || visits%32==0)) {
                                    // Report a fixed physical pair, before and after UI smoothing.
                                    short_report(&probe);
                                    float ai=mid_i[1],aq=mid_q[1],bi=acc_i[1]-ai,bq=acc_q[1]-aq;
                                    float raw=hypotf(acc_i[1],acc_q[1])/INTEGRATION_SAMPLES;
                                    float half=(hypotf(ai,aq)+hypotf(bi,bq))/INTEGRATION_SAMPLES;
                                    double offset=atan2(ai*bq-aq*bi,ai*bi+aq*bq)*EXACT_RX_RATE/(M_PI*INTEGRATION_SAMPLES);
                                    fprintf(stderr,"RX t=%.3f jumps=%u TX0/RX1 half=%.5f raw=%.5f phase=%+.1f deg half_df=%+.2f Hz ring_peak=%.1f%% ",
                                       now_s(),jumps,half,raw,atan2(acc_q[1],acc_i[1])*180/M_PI,offset,100.0*max_used/ri.ring_size);
                                    max_used=0;
                                    health(fd_rx);
                                }
                                pthread_mutex_lock(&g_phasor_mutex);
                                for (int ch = 0; ch < NUM_CHANNELS; ch++) {
                                    if (ch == current_tx) continue;

                                    float norm_i = acc_i[ch] / (float)INTEGRATION_SAMPLES;
                                    float norm_q = acc_q[ch] / (float)INTEGRATION_SAMPLES;
                                    
                                    local_phasor_i[ch][current_tx] = (1.0f - EMA_ALPHA) * local_phasor_i[ch][current_tx] + EMA_ALPHA * norm_i;
                                    local_phasor_q[ch][current_tx] = (1.0f - EMA_ALPHA) * local_phasor_q[ch][current_tx] + EMA_ALPHA * norm_q;
                                    
                                    g_phasor_i[ch][current_tx] = local_phasor_i[ch][current_tx];
                                    g_phasor_q[ch][current_tx] = local_phasor_q[ch][current_tx];
                                    
                                    acc_i[ch] = 0.0f;
                                    acc_q[ch] = 0.0f;
                                }
                                pthread_mutex_unlock(&g_phasor_mutex);

                                if (current_tx == 0) {
                                    float peak = 0.0f;
                                    for (int ch = 1; ch < NUM_CHANNELS; ch++) {
                                        float m = hypotf(local_phasor_i[ch][0], local_phasor_q[ch][0]);
                                        if (m > peak) peak = m;
                                    }
                                    static int mag_logs;
                                    if (mag_logs < 4) {
                                        fprintf(stderr, "peak |phasor| TX0 bistatic = %.5f (scale 1000 -> %.1f px)\n",
                                                peak, peak * 1000.0f);
                                        fflush(stderr);
                                        mag_logs++;
                                    }
                                }
                                
                                sample_count = 0;
                                current_tx = (current_tx + 1) % NUM_CHANNELS;
                                switch_tx_antenna(fd_rx, current_tx);
                                
                                // --- CRITICAL FIX: Dynamic Pipeline Purging ---
                                // Query the ring buffer immediately after the SPI switch.
                                // Any data currently in RAM was captured BEFORE the switch finished.
                                struct csi_ring_info sync_ri; //
                                uint32_t stale_frames = 0;
                                if (ioctl(fd_rx, CSI_IOC_GET_RING_INFO, &sync_ri) == 0) { //
                                    uint32_t stale_bytes = (sync_ri.head >= sync_ri.tail) ? //
                                                           (sync_ri.head - sync_ri.tail) : 
                                                           (sync_ri.ring_size - (sync_ri.tail - sync_ri.head));
                                    // The current span is consumed only after the loop. Exclude its processed prefix.
                                    uint32_t total=stale_bytes/BYTES_PER_FRAME;
                                    stale_frames=total>n+1 ? total-(n+1) : 0;
                                }
                                
                                // Flush the past (stale backlog) + the future (analog settling)
                                flush_target = stale_frames + FLUSH_SAMPLES;
                                is_flushing = true;
                                flush_count = 0;
                            }
                        } else {
                            flush_count++;
                            if (flush_count >= flush_target) {
                                is_flushing = false;
                            }
                        }
                        
                        phase_acc += phase_step; 
                    }

                    uint32_t consumed_bytes = frames_contig * BYTES_PER_FRAME;
                    if (ioctl(fd_rx, CSI_IOC_CONSUME_BYTES, &consumed_bytes) < 0) {
                        perror("Consume error"); worker_result=EXIT_FAILURE; break;
                    }
                    mon.maxbusy=fmax(mon.maxbusy,now_s()-read_at);
                }
        }
    }

done:
    g_running=0;
    if (configured) {
        radio_tx_standby(fd_rx);
        if (verify_reg(fd_rx,0x23,1,1)) {
            fprintf(stderr,"WARNING: unable to verify TX disable. Check hardware.\n");
            worker_result=EXIT_FAILURE;
        }
        if (use_nco && have_step) {
            uint16_t ctl;
            if (!jtag_read_u16(fd_rx,0x26,&ctl)) jtag_write_u16(fd_rx,0x26,ctl&4);
            jtag_write_u16(fd_rx,0x2f,saved_step);
        }
    }
    if (launched) {
        pthread_join(producer,NULL);
        if (tx.failed) worker_result=EXIT_FAILURE;
        for (int n=0;n<100 && panel_value("queued")>0;n++) usleep(5000);
    }
    if (buf) {
        memset(buf,0,TX_PAYLOAD_BYTES);
        if (present(txfd,buf)) fprintf(stderr,"Zero frame unconfirmed\n");
        free(buf);
    }
    if (txfd>=0) close(txfd);
    if (leased) ioctl(fd_rx, CSI_IOC_JTAG_RELEASE_LEASE);
    if (ring!=MAP_FAILED) munmap(ring,map_len);
    if (fd_rx>=0) close(fd_rx);
    return NULL;
}

// GUI Helper
void draw_phasor(SDL_Renderer *ren, int cx, int cy, float i_val, float q_val, float scale) {
    int ex = cx + (int)lroundf(i_val * scale);
    int ey = cy - (int)lroundf(q_val * scale);
    SDL_RenderDrawLine(ren, cx, cy, ex, ey);
    SDL_RenderDrawLine(ren, cx + 1, cy, ex + 1, ey);
    SDL_Rect tip = { ex - 3, ey - 3, 6, 6 };
    SDL_RenderFillRect(ren, &tip);
}

// Main UI thread
int main(int argc,char **argv) {
    if (argc==2 && !strcmp(argv[1],"--check")) return check_only();
    int out=1;
    for (int j=1;j<argc;++j) {
        if (!strcmp(argv[j],"--keep-going")) keep_going=true;
        else if (!strcmp(argv[j],"--headless")) headless=true;
        else if (!strcmp(argv[j],"--span")) span_limit=true;
        else argv[out++]=argv[j];
    }
    argc=out;
    use_nco=argc==2 && !strcmp(argv[1],"--nco");
    periodic=argc==2 && !strcmp(argv[1],"--periodic");
    inject=argc==2 && !strcmp(argv[1],"--inject-stall");
    bool test=argc==2 && !strcmp(argv[1],"--self-test");
    if (argc>2 || (argc==2 && !test && !use_nco && !periodic && !inject)) {
        fprintf(stderr,"Usage: %s [--periodic | --nco | --inject-stall | --check | --self-test] [--keep-going] [--headless] [--span]\n",argv[0]);return 1;
    }
    ddc_hz=use_nco ? NCO_STEP*87500000.0/65536.0 : periodic?CYCLES/FRAME_S:STREAM_HZ;
    fprintf(stderr,"%s reference %.6f Hz, RX %.6f samples/s per channel\n",
        use_nco?"FPGA NCO":periodic?"DSI periodic":"DSI streaming",ddc_hz,EXACT_RX_RATE);
    if (!periodic && !use_nco)
        fprintf(stderr,"Budget %.4f ms/frame, %.4f fps, expected one-repeat phase step %+.2f deg\n",
                FRAME_S*1000,1/FRAME_S,remainder(-360*STREAM_HZ*FRAME_S,360));
    struct sigaction sa = {0};
    sa.sa_handler = request_stop;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    init_luts();
    if (test) {
        int8_t *p=make_frame();
        if (!p) return 1;
        double i=0,q=0;
        for (uint64_t n=0;n<PAIR_COUNT;n++) {
            if (p[n*4]!=p[n*4+2] || p[n*4+1]!=p[n*4+3]) return 1;
            double a=2*M_PI*n*CYCLES/PAIR_COUNT;
            i+=p[n*4]*cos(a)+p[n*4+1]*sin(a);
            q+=p[n*4+1]*cos(a)-p[n*4]*sin(a);
        }
        uint64_t phase=0;
        double err=0;
        for (int f=0; f<3; ++f) {
            phase=fill_stream(p,phase);
            for (uint64_t n=0;n<PAIR_COUNT;n++) {
                if (p[n*4]!=p[n*4+2] || p[n*4+1]!=p[n*4+3]) return 1;
                double a=2*M_PI*(f+n/(double)PAIR_COUNT)*STREAM_HZ*FRAME_S;
                err=fmax(err,hypot(p[n*4]-127*cos(a),p[n*4+1]-127*sin(a)));
            }
        }
        fprintf(stderr,"Streaming max CS8 error over three frames %.5f\n",err);
        if (err>0.75) return 1;
        free(p);
        double mag=hypot(i,q)/(PAIR_COUNT*127.0);
        fprintf(stderr,"Frame correlation %.6f\n",mag);
        return fabs(mag-1)>0.001;
    }

    if (headless) {rx_thread_func(NULL);return worker_result;}
    if (SDL_Init(SDL_INIT_VIDEO) != 0) { fprintf(stderr, "SDL_Init Error\n"); return EXIT_FAILURE; }
    SDL_Window *win = SDL_CreateWindow("4x4 MIMO Near-Field Phasors", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, WIN_W, WIN_H, SDL_WINDOW_SHOWN);
    if (!win) { fprintf(stderr,"%s\n",SDL_GetError());return 1; }
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    SDL_RaiseWindow(win);

    pthread_t rx_thread;
    if (!win || !ren || pthread_create(&rx_thread,NULL,rx_thread_func,NULL)) {
        fprintf(stderr,"Cannot start UI or RX thread: %s\n",SDL_GetError()); return 1;
    }

    float display_scale = 1000.0f; 
    
    float ui_i[NUM_CHANNELS][NUM_CHANNELS] = {0};
    float ui_q[NUM_CHANNELS][NUM_CHANNELS] = {0};
    float cal_i[NUM_CHANNELS][NUM_CHANNELS] = {0};
    float cal_q[NUM_CHANNELS][NUM_CHANNELS] = {0};
    
    SDL_Color tx_colors[4] = {
        {255, 50,  50,  255},  // TX0: Red
        {50,  255, 50,  255},  // TX1: Green
        {50,  200, 255, 255},  // TX2: Cyan
        {255, 255, 50,  255}   // TX3: Yellow
    };

    unsigned ui_epoch=0;
    SDL_Event ev;
    
    while (g_running) {
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT || (ev.type == SDL_KEYDOWN &&
                (ev.key.keysym.sym == SDLK_ESCAPE || ev.key.keysym.sym == SDLK_q))) {
                g_running = 0;
            }
            else if (ev.type == SDL_KEYDOWN) {
                if (ev.key.keysym.sym == SDLK_SPACE) {
                    pthread_mutex_lock(&g_phasor_mutex);
                    ui_epoch=epoch;
                    for (int rx = 0; rx < NUM_CHANNELS; rx++) {
                        for (int tx = 0; tx < NUM_CHANNELS; tx++) {
                            // Only calibrate the active bistatic pathways
                            if (rx == tx) continue;
                            cal_i[rx][tx] = g_phasor_i[rx][tx];
                            cal_q[rx][tx] = g_phasor_q[rx][tx];
                        }
                    }
                    pthread_mutex_unlock(&g_phasor_mutex);
                    printf("Calibration Latched! Direct path offset zeroed for bistatic pathways.\n");
                    fflush(stdout);
                }
                else if (ev.key.keysym.sym == SDLK_UP || ev.key.keysym.sym == SDLK_KP_PLUS
                         || ev.key.keysym.sym == SDLK_EQUALS || ev.key.keysym.sym == SDLK_PLUS) {
                    display_scale *= 1.2f;
                    printf("Scale: %.1f\n", display_scale);
                    fflush(stdout);
                }
                else if (ev.key.keysym.sym == SDLK_DOWN || ev.key.keysym.sym == SDLK_KP_MINUS
                         || ev.key.keysym.sym == SDLK_MINUS) {
                    display_scale /= 1.2f;
                    printf("Scale: %.1f\n", display_scale);
                    fflush(stdout);
                }
            }
        }

        pthread_mutex_lock(&g_phasor_mutex);
        if (ui_epoch!=epoch) {
            ui_epoch=epoch;
            memset(cal_i,0,sizeof cal_i);memset(cal_q,0,sizeof cal_q);
        }
        for (int rx = 0; rx < NUM_CHANNELS; rx++) {
            for (int tx = 0; tx < NUM_CHANNELS; tx++) {
                if (rx == tx) continue;
                ui_i[rx][tx] = g_phasor_i[rx][tx];
                ui_q[rx][tx] = g_phasor_q[rx][tx];
            }
        }
        pthread_mutex_unlock(&g_phasor_mutex);

        SDL_SetRenderDrawColor(ren, 20, 20, 20, 255);
        SDL_RenderClear(ren);

        int half_w = WIN_W / 2;
        int half_h = WIN_H / 2;
        
        SDL_SetRenderDrawColor(ren, 70, 70, 70, 255);
        SDL_RenderDrawLine(ren, half_w, 0, half_w, WIN_H);
        SDL_RenderDrawLine(ren, 0, half_h, WIN_W, half_h);

        for (int rx = 0; rx < NUM_CHANNELS; rx++) {
            int cx = (rx % 2 == 0) ? (half_w / 2) : (half_w + half_w / 2);
            int cy = (rx < 2)      ? (half_h / 2) : (half_h + half_h / 2);
            
            SDL_SetRenderDrawColor(ren, 100, 100, 100, 255);
            SDL_RenderDrawLine(ren, cx - 10, cy, cx + 10, cy);
            SDL_RenderDrawLine(ren, cx, cy - 10, cx, cy + 10);
            
            for (int tx = 0; tx < NUM_CHANNELS; tx++) {
                // Do not render the saturated monostatic pathway
                if (rx == tx) continue;

                float disp_i = ui_i[rx][tx] - cal_i[rx][tx];
                float disp_q = ui_q[rx][tx] - cal_q[rx][tx];
                
                SDL_SetRenderDrawColor(ren, tx_colors[tx].r, tx_colors[tx].g, tx_colors[tx].b, 255);
                draw_phasor(ren, cx, cy, disp_i, disp_q, display_scale);
            }
        }

        SDL_RenderPresent(ren);
    }


    pthread_join(rx_thread, NULL);
    
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    
    return worker_result;
}
