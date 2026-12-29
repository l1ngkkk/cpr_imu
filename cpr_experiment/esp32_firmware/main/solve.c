/* ESP32 后期解算：与主机 capture_analysis 同口径（27 特征 Ridge + 会话指标） */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "solve.h"
#include "model_weights.h"
#include "out.h"
#include "ble_nus.h"
#include "display.h"
#include "mbedtls/base64.h"

#define MAXN SOLVE_MAX_SAMPLES
#define MAXB 256
#define G 9.80665f
#define ACC_LSB 0.122f
#define GYR_LSB (0.0175f * 3.14159265f / 180.0f)

EXT_RAM_BSS_ATTR static float av[MAXN], vv[MAXN], dd[MAXN], bp[MAXN], dfi[MAXN], abp[MAXN], abp6[MAXN], ah[MAXN];
EXT_RAM_BSS_ATTR static float ds[MAXN], tmpbuf[MAXN], wobuf[MAXN];
EXT_RAM_BSS_ATTR static float colbuf[5][MAXN];
EXT_RAM_BSS_ATTR static float fre[8192], fim[8192];
EXT_RAM_BSS_ATTR static float acc[MAXN][3], gyr[MAXN][3];
EXT_RAM_BSS_ATTR static float curve_arr[MAXN];
static int b_i0[MAXB], b_i1[MAXB], b_i2[MAXB];
static int k_i0[MAXB], k_i1[MAXB], k_i2[MAXB];
static float dl[MAXB], amp[MAXB], depths[MAXB], resids[MAXB], strokes[MAXB], rates[MAXB], tb[MAXB], dts[MAXB];

static int np2(int n){ int p=1; while(p<n) p<<=1; return p; }

static void fft(float*re, float*im, int n, int inv)
{
    for (int i=1, j=0; i<n; i++) {
        int bit = n>>1;
        for (; j & bit; bit>>=1) j ^= bit;
        j ^= bit;
        if (i<j) { float t=re[i];re[i]=re[j];re[j]=t; t=im[i];im[i]=im[j];im[j]=t; }
    }
    for (int len=2; len<=n; len<<=1) {
        float ang = 2*3.14159265f/len * (inv?1:-1);
        float wr=cosf(ang), wi=sinf(ang);
        for (int i=0;i<n;i+=len) {
            float cr=1, ci=0;
            for (int k=0;k<len/2;k++) {
                int a=i+k, b=i+k+len/2;
                float ur=re[a], ui=im[a];
                float vr=re[b]*cr - im[b]*ci, vi=re[b]*ci + im[b]*cr;
                re[a]=ur+vr; im[a]=ui+vi; re[b]=ur-vr; im[b]=ui-vi;
                float nr=cr*wr-ci*wi; ci=cr*wi+ci*wr; cr=nr;
            }
        }
    }
    if (inv) for (int i=0;i<n;i++){ re[i]/=n; im[i]/=n; }
}

static void bp_zero(const float*x, float*out, int n, int N, float f0, float f1, float fs)
{
    memset(fre,0,sizeof(float)*N); memset(fim,0,sizeof(float)*N);
    for (int i=0;i<n;i++) fre[i]=x[i];
    fft(fre,fim,N,0);
    for (int k=0;k<N;k++) {
        float f = (k<=N/2)? (float)k*fs/N : (float)(k-N)*fs/N;
        float af = fabsf(f);
        if (!(af>=f0 && af<=f1)) { fre[k]=0; fim[k]=0; }
    }
    fft(fre,fim,N,1);
    for (int i=0;i<n;i++) out[i]=fre[i];
}

static void double_int(const float*x, float*out, int n, int N, float fs)
{
    memset(fre,0,sizeof(float)*N); memset(fim,0,sizeof(float)*N);
    for (int i=0;i<n;i++) fre[i]=x[i];
    fft(fre,fim,N,0);
    for (int k=0;k<N;k++) {
        float f = (k<=N/2)? (float)k*fs/N : (float)(k-N)*fs/N;
        float af=fabsf(f);
        if (af>=0.8f && af<=6.0f && af>1e-9f) {
            float w=2*3.14159265f*af; float h=-1.0f/(w*w);
            fre[k]*=h; fim[k]*=h;
        } else { fre[k]=0; fim[k]=0; }
    }
    fft(fre,fim,N,1);
    for (int i=0;i<n;i++) out[i]=fre[i];
}

static void biquad(float*x, int n, float fs, float fc, int hp)
{
    float w0=2*3.14159265f*fc/fs, cw=cosf(w0), sw=sinf(w0);
    float al=sw/1.41421356f, a0=1+al;
    float b0,b1,b2,a1,a2;
    if (hp){ b0=(1+cw)/2/a0; b1=-(1+cw)/a0; b2=(1+cw)/2/a0; }
    else   { b0=(1-cw)/2/a0; b1=(1-cw)/a0;  b2=(1-cw)/2/a0; }
    a1=-2*cw/a0; a2=(1-al)/a0;
    float x1=0,x2=0,y1=0,y2=0;
    for (int i=0;i<n;i++){
        float y=b0*x[i]+b1*x1+b2*x2-a1*y1-a2*y2;
        x2=x1;x1=x[i];y2=y1;y1=y;x[i]=y;
    }
}

static void bandpass(float*x, int n, float fs)
{
    biquad(x,n,fs,1.0f,1); biquad(x,n,fs,1.0f,1);
    biquad(x,n,fs,8.0f,0); biquad(x,n,fs,8.0f,0);
}

static float win_int(const float*seg, int n, float fs, float*out)
{
    if (n<8) return 0;
    float dt=1/fs; float v=0,d=0;
    for (int i=0;i<n;i++){ v+=seg[i]*dt; tmpbuf[i]=v; }
    float tlast=(n-1)*dt;
    for (int i=0;i<n;i++){ v=tmpbuf[i]-tmpbuf[n-1]*(i*dt)/tlast; d+=v*dt; out[i]=d; }
    float d0=out[0], dl=out[n-1];
    float mn=1e9,mx=-1e9;
    for (int i=0;i<n;i++){ out[i]-= d0+(dl-d0)*(i*dt)/tlast; if(out[i]<mn)mn=out[i]; if(out[i]>mx)mx=out[i]; }
    return mx-mn;
}

static float sinfit(const float*seg, int n, float fs, int nh)
{
    if (n<12) return 0;
    float T=n/fs, w=2*3.14159265f/T;
    int dim=2*nh+1;
    float XtX[5][5]={0}, Xty[5]={0};
    for (int i=0;i<n;i++){
        float t=i/fs;
        for (int h=1;h<=nh;h++){ colbuf[2*(h-1)][i]=sinf(h*w*t); colbuf[2*(h-1)+1][i]=cosf(h*w*t); }
        colbuf[2*nh][i]=1;
    }
    for (int a=0;a<dim;a++) for (int b=0;b<dim;b++){
        float s=0; for (int i=0;i<n;i++) s+=colbuf[a][i]*colbuf[b][i];
        XtX[a][b]=s;
    }
    for (int a=0;a<dim;a++){ float s=0; for (int i=0;i<n;i++) s+=colbuf[a][i]*seg[i]; Xty[a]=s; }
    /* gaussian elim */
    for (int c=0;c<dim;c++){
        int p=c; for (int r=c+1;r<dim;r++) if (fabsf(XtX[r][c])>fabsf(XtX[p][c])) p=r;
        if (fabsf(XtX[p][c])<1e-12f) return 0;
        for (int k=0;k<dim;k++){ float t=XtX[c][k];XtX[c][k]=XtX[p][k];XtX[p][k]=t; }
        { float t=Xty[c];Xty[c]=Xty[p];Xty[p]=t; }
        for (int r=0;r<dim;r++) if (r!=c){
            float f=XtX[r][c]/XtX[c][c];
            for (int k=0;k<dim;k++) XtX[r][k]-=f*XtX[c][k];
            Xty[r]-=f*Xty[c];
        }
    }
    float c0=Xty[0]/XtX[0][0], c1=Xty[1]/XtX[1][1];
    return 2*sqrtf(c0*c0+c1*c1)/(w*w);
}

void solve_run(const uint32_t *t_ms, const int16_t raw[][7], int n, float fs, float wt_kg)
{
    if (n<64) {
        display_show_result(0, 0.0f, 0.0f, 0.0f, 0.0f, wt_kg);
        printf("#SESSION {\"beats\":0,\"freq\":0.0,\"depth\":0.0,\"pass\":0.0,\"recoil\":0.0,\"wt\":%.0f}\n", wt_kg);
        return;
    }
    if (n>MAXN) n=MAXN;
    int N=np2(n); if (N>8192) N=8192;
    float dt=1/fs;

    /* acc mg / gyr rad + bias */
    for (int i=0;i<n;i++){
        for (int k=0;k<3;k++){ acc[i][k]=raw[i][k]*ACC_LSB; gyr[i][k]=raw[i][3+k]*GYR_LSB; }
    }
    int nb=(int)(2*fs); if (nb>n) nb=n;
    float bias[3]={0,0,0}; int cnt=0;
    for (int i=0;i<nb;i++){
        float m=sqrtf(acc[i][0]*acc[i][0]+acc[i][1]*acc[i][1]+acc[i][2]*acc[i][2]);
        if (fabsf(m-1000)<60){ for(int k=0;k<3;k++) bias[k]+=gyr[i][k]; cnt++; }
    }
    if (cnt>0) for(int k=0;k<3;k++) bias[k]/=cnt;
    for (int i=0;i<n;i++) for(int k=0;k<3;k++) gyr[i][k]-=bias[k];

    /* vertical EMA + ah */
    float u[3]={0,0,1};
    { float m=sqrtf(acc[0][0]*acc[0][0]+acc[0][1]*acc[0][1]+acc[0][2]*acc[0][2]);
      if (m>1) for(int k=0;k<3;k++) u[k]=acc[0][k]/m; }
    float a=dt/(1.0f+dt);
    for (int i=0;i<n;i++){
        float m=sqrtf(acc[i][0]*acc[i][0]+acc[i][1]*acc[i][1]+acc[i][2]*acc[i][2]);
        if (m>1){ for(int k=0;k<3;k++) u[k]+=a*(acc[i][k]/m-u[k]);
            float nu=sqrtf(u[0]*u[0]+u[1]*u[1]+u[2]*u[2]); if(nu>0) for(int k=0;k<3;k++) u[k]/=nu; }
        float dot=acc[i][0]*u[0]+acc[i][1]*u[1]+acc[i][2]*u[2];
        av[i]=dot-1000;
        ah[i]=sqrtf(fmaxf(m*m-dot*dot,0));
    }
    /* 扣除 av 慢变基线（τ=0.5s），与实时链同口径：去掉传感器零偏/姿态滞后偏置 */
    { float ab = dt / (0.5f + dt), bias = 0.0f;
      for (int i = 0; i < n; i++) { bias += ab * (av[i] - bias); av[i] -= bias; } }
    /* leaky */
    float w0=2*3.14159265f*0.5f, v=0,d=0;
    for (int i=0;i<n;i++){ v+=(av[i]*G-w0*v)*dt; d+=(v-w0*d)*dt; vv[i]=v; dd[i]=d; }
    /* smoothed d for S1 */
    { int W=(int)(0.10f*fs); if(W<3)W=3; float sum=0;
      for (int i=0;i<n;i++){ sum+=dd[i]; if(i>=W) sum-=dd[i-W]; ds[i]=sum/(i+1<W?i+1:W); } }
    /* whole-signal transforms */
    memcpy(bp,av,sizeof(float)*n); bandpass(bp,n,fs);
    double_int(av,dfi,n,N,fs);
    bp_zero(av,abp,n,N,0.8f,6.0f,fs);
    bp_zero(av,abp6,n,N,0.5f,8.0f,fs);

    /* events + cycles */
    int ne=0; static int ei[MAXB*3]; static int ek[MAXB*3];
    int prev=1; uint32_t lastev=0;
    for (int i=1;i<n;i++){
        int s=(vv[i]>=0)?1:-1; int kind=0;
        if (prev<0&&s>0) kind=1; else if (prev>0&&s<0) kind=2;
        prev=s;
        if (kind && (i-lastev)>=(int)(0.15f*fs)) { lastev=i; if(ne<MAXB*3){ ei[ne]=i; ek[ne]=kind; ne++; } }
    }
    int nc=0;
    for (int j=0;j+2<ne && nc<MAXB;j++){
        if (ek[j]==1&&ek[j+1]==2&&ek[j+2]==1){ b_i0[nc]=ei[j]; b_i1[nc]=ei[j+1]; b_i2[nc]=ei[j+2]; nc++; }
    }

    /* session duty / g_ratio */
    float duty=0, gratio=0;
    { int nd=0; int na=0;
      for (int c=0;c<nc;c++){
        int i0=b_i0[c], i2=b_i2[c]; float T=(i2-i0)/fs;
        if (!(T>0.3f&&T<1.2f)) continue;
        int nn=i2-i0; if (nn<20) continue;
        float w=2*3.14159265f/T, S=0,C=0;
        for (int i=0;i<nn;i++){ float t=i/fs; S+=bp[i0+i]*sinf(w*t); C+=bp[i0+i]*cosf(w*t); }
        float A1=2.0f/nn*sqrtf(S*S+C*C);
        if (A1<1e-6f) continue;
        dl[nd++]=(float)(b_i1[c]-i0)/(i2-i0); amp[na++]=A1;
      }
      if (nd>=8){ /* median duty */
        for (int i=1;i<nd;i++){ float x=dl[i]; int j=i-1; while(j>=0&&dl[j]>x){dl[j+1]=dl[j];j--;} dl[j+1]=x; }
        duty=dl[nd/2];
        for (int i=1;i<na;i++){ float x=amp[i]; int j=i-1; while(j>=0&&amp[j]>x){amp[j+1]=amp[j];j--;} amp[j+1]=x; }
        float arms=amp[na/2];
        /* g_rms over act */
        float thr=0; { memcpy(tmpbuf,bp,sizeof(float)*n);
          for (int i=1;i<n;i++){ float x=fabsf(tmpbuf[i]); int j=i-1; while(j>=0&&fabsf(tmpbuf[j])>x){tmpbuf[j+1]=tmpbuf[j];j--;} tmpbuf[j+1]=x; }
          thr=0.25f*tmpbuf[(int)(0.99f*n)]; }
        float gs=0; int gn=0;
        for (int i=0;i<n;i++) if (fabsf(bp[i])>thr){ float gm=sqrtf(gyr[i][0]*gyr[i][0]+gyr[i][1]*gyr[i][1]+gyr[i][2]*gyr[i][2]);
            float gd=gm*180.0f/3.14159265f; gs+=gd*gd; gn++; }
        if (gn>20 && arms>0) gratio=sqrtf(gs/gn)/(arms*1e-3f*G);
      }
    }

    /* per-beat features + model */
    int kept=0;
    for (int c=0;c<nc;c++){
        int i0=b_i0[c], i1=b_i1[c], i2=b_i2[c];
        float T=(i2-i0)/fs;
        if (!(T>0.25f&&T<1.5f)) continue;
        float s1=0; { float mn=1e9,mx=-1e9; for (int i=i0;i<=i2;i++){ if(ds[i]<mn)mn=ds[i]; if(ds[i]>mx)mx=ds[i]; } s1=mx-mn; }
        if (s1<5) continue;
        float rate=60/T;
        float X[27];
        X[0]=0; /* S0 interp */
        { float d0=dd[i0], d1=dd[i1];
          /* interp at i0,i1 */
          float f0=0,f1=0;
          if (i0>0){ float den=vv[i0]-vv[i0-1]; f0=(fabsf(den)>1e-12f)? -vv[i0-1]/den:0.5f; f0=fminf(fmaxf(f0,0),1); d0=dd[i0-1]+f0*(dd[i0]-dd[i0-1]); }
          if (i1>0){ float den=vv[i1]-vv[i1-1]; f1=(fabsf(den)>1e-12f)? -vv[i1-1]/den:0.5f; f1=fminf(fmaxf(f1,0),1); d1=dd[i1-1]+f1*(dd[i1]-dd[i1-1]); }
          X[0]=d1-d0; }
        X[1]=s1;
        { float mn=1e9,mx=-1e9; for (int i=i0;i<=i2;i++){ if(dfi[i]<mn)mn=dfi[i]; if(dfi[i]>mx)mx=dfi[i]; } X[2]=mx-mn; }
        X[3]=sinfit(av+i0, i2-i0+1, fs, 1);
        X[4]=sinfit(av+i0, i2-i0+1, fs, 2);
        X[5]=win_int(abp+i0, i2-i0+1, fs, wobuf);
        X[6]=win_int(abp6+i0, i2-i0+1, fs, wobuf);
        X[7]=duty; X[8]=gratio; X[9]=rate;
        /* NEW */
        float gm=0,gp=0,gi=0,gx=0,gy=0,gz=0,ahr=0,ahp=0,avr=0;
        for (int i=i0;i<=i2;i++){
            float m=sqrtf(gyr[i][0]*gyr[i][0]+gyr[i][1]*gyr[i][1]+gyr[i][2]*gyr[i][2]);
            gm+=m*m; if(m>gp)gp=m; gi+=m;
            gx+=gyr[i][0]*gyr[i][0]; gy+=gyr[i][1]*gyr[i][1]; gz+=gyr[i][2]*gyr[i][2];
            ahr+=ah[i]*ah[i]; if(ah[i]>ahp)ahp=ah[i];
            avr+=av[i]*av[i];
        }
        int nn=i2-i0+1;
        float g_rms=sqrtf(gm/nn), av_rms=sqrtf(avr/nn);
        X[10]=g_rms; X[11]=gp; X[12]=gi/fs;
        X[13]=sqrtf(gx/nn); X[14]=sqrtf(gy/nn); X[15]=sqrtf(gz/nn);
        X[16]=sqrtf(ahr/nn); X[17]=ahp; X[18]=av_rms;
        X[19]=g_rms/(av_rms/G+1e-9f);
        /* tilt_pp = cumsum(gm)/fs pp */
        float csum=0,tmn=1e9,tmx=-1e9;
        for (int i=i0;i<=i2;i++){ float m=sqrtf(gyr[i][0]*gyr[i][0]+gyr[i][1]*gyr[i][1]+gyr[i][2]*gyr[i][2]);
            csum+=m/fs; if(csum<tmn)tmn=csum; if(csum>tmx)tmx=csum; }
        float tilt=tmx-tmn;
        X[20]=tilt; X[21]=s1/(fmaxf(tilt,0.05f)+1e-6f);
        /* rec features i1..i2 */
        int rn=i2-i1+1;
        if (rn>6){
            float rs=0,rp=0; for (int i=i1;i<=i2;i++){ rs+=av[i]*av[i]; float e=fabsf(av[i]); if(e>rp)rp=e; }
            X[22]=sqrtf(rs/rn); X[23]=rp;
            /* decay: first two peaks of |av| */
            float decay=0; int p1=-1,p2=-1;
            for (int i=i1+1;i<i2;i++){ float e=fabsf(av[i]);
                if (e>fabsf(av[i-1])&&e>=fabsf(av[i+1])){ if(p1<0)p1=i; else if(p2<0){p2=i;break;} } }
            if (p1>=0&&p2>p1){ float a1=fabsf(av[p1]), a2=fabsf(av[p2]);
                if (a1>1e-6f&&a2>1e-6f) decay=logf(a1/a2)/((p2-p1)/fs); }
            X[24]=decay;
            int zc=0; for (int i=i1+1;i<=i2;i++) if ((av[i]>=0)!=(av[i-1]>=0)) zc++;
            X[25]=(float)zc/(rn/fs);
        } else { X[22]=0;X[23]=0;X[24]=0;X[25]=0; }
        X[26]=wt_kg;
        /* ridge */
        float dep=W_INTERCEPT, res=W_RES_INTERCEPT;
        for (int k=0;k<27;k++){ float z=(X[k]-W_MU[k])/W_SD[k]; dep+=W_COEF[k]*z; res+=W_RES_COEF[k]*z; }
        float f=rate/60; float K=1+1/(4*f*f);
        res=fminf(res, dep-1.0f);   /* 与 PC 同口径：回弹残余 < 深度 */
        depths[kept]=dep; resids[kept]=res; strokes[kept]=K*s1; rates[kept]=rate; tb[kept]=(float)t_ms[i1]/1000;
        k_i0[kept]=i0; k_i1[kept]=i1; k_i2[kept]=i2;
        printf("#SOLVED %d %.2f %.2f %.2f %.2f %.1f\n", kept, tb[kept], dep, res, K*s1, rate);
        if (ble_nus_connected()) vTaskDelay(pdMS_TO_TICKS(8));  /* 蓝牙限速防 mbuf 丢包 */
        kept++;
    }
    /* metrics */
    float mean=0, pass=0, recoil=0, freq=0;
    if (kept>0){
        for (int i=0;i<kept;i++){ mean+=depths[i];
            if (depths[i]>=50.5f&&depths[i]<=59.5f) pass++;
            if (resids[i]<15.0f) recoil++; }
        mean/=kept; pass=100*pass/kept; recoil=100*recoil/kept;
        if (kept>=2){
            int nd=0;
            for (int i=1;i<kept;i++){ float x=tb[i]-tb[i-1]; if (x>0.25f&&x<1.5f) dts[nd++]=x; }
            if (nd>0){ for (int i=1;i<nd;i++){ float x=dts[i]; int j=i-1; while(j>=0&&dts[j]>x){dts[j+1]=dts[j];j--;} dts[j+1]=x; }
                freq=60/dts[nd/2]; }
        }
    }

    /* 解算完成：立即把屏幕切换为最终结果页（替代最后一拍实时结果），再继续回传曲线/原始帧 */
    display_show_result(kept, freq, mean, pass, recoil, wt_kg);

    /* ---- 重建完整深度曲线（与 PC capture_analysis.imu_beats 同口径）----
     * 0.1s 居中平滑位移；每拍内 [i0,i2] 线性映射到 [回弹残余 r, 模型深度 dep]，
     * 顶点（最小位移处）= 回弹残余 r。非按压段取静息常数 3.23mm。 */
    {
        int W = (int)(0.10f * fs); if (W < 3) W = 3;
        int half = W / 2;
        for (int i = 0; i < n; i++) {
            float ssum = 0;
            for (int j = i - half; j < i - half + W; j++)
                if (j >= 0 && j < n) ssum += dd[j];
            tmpbuf[i] = ssum / (float)W;
        }
        for (int i = 0; i < n; i++) curve_arr[i] = 3.23f;
        for (int b = 0; b < kept; b++) {
            int i0 = k_i0[b], i2 = k_i2[b];
            float top = 1e9f, mx = -1e9f; int itop = i0;
            for (int i = i0; i <= i2; i++) {
                float s = tmpbuf[i];
                if (s < top) { top = s; itop = i; }
                if (s > mx) mx = s;
            }
            float raw = mx - top;
            float r = resids[b], span = depths[b] - r;
            if (raw < 1e-6f) { for (int i = i0; i <= i2; i++) curve_arr[i] = r; }
            else { for (int i = i0; i <= i2; i++) curve_arr[i] = r + (tmpbuf[i] - top) * (span / raw); }
            k_i0[b] = itop;     /* 复用：记录回弹顶点样本下标 */
        }
    }

    /* 回弹顶点（= 回弹残余）逐拍输出 */
    for (int b = 0; b < kept; b++)
        printf("#RECOIL %d %.3f %.2f\n", b, (double)((float)t_ms[k_i0[b]] / 1000.0f), (double)resids[b]);

    /* 连续深度曲线打包发送：每点 6B = uint32 t_ms + uint16 depth(0.01mm)，每行 base64 20 点 ≈169B */
    {
        uint8_t pack[120]; char b64[200];
        printf("#CURVE_START n=%d\n", n);
        for (int idx = 0; idx < n; ) {
            int cnt = (n - idx >= 20) ? 20 : (n - idx);
            uint8_t *p = pack;
            for (int k = 0; k < cnt; k++) {
                uint32_t tt = t_ms[idx + k];
                float cv = curve_arr[idx + k];
                if (cv < 0) cv = 0;
                if (cv > 655.35f) cv = 655.35f;
                uint16_t dv = (uint16_t)(cv * 100.0f + 0.5f);
                memcpy(p, &tt, 4); p += 4;
                memcpy(p, &dv, 2); p += 2;
            }
            size_t olen = 0;
            if (mbedtls_base64_encode((unsigned char *)b64, sizeof(b64), &olen,
                                      pack, (size_t)cnt * 6) != 0) break;
            b64[olen] = 0;
            while (ble_nus_connected() && ble_nus_tx_free() < (int)olen + 64)
                vTaskDelay(pdMS_TO_TICKS(10));
            printf("#CURVEB %s\n", b64);
            idx += cnt;
        }
        printf("#CURVE_END %d\n", n);
    }

    if (ble_nus_connected()) vTaskDelay(pdMS_TO_TICKS(30));
    printf("#SESSION {\"beats\":%d,\"freq\":%.1f,\"depth\":%.2f,\"pass\":%.1f,\"recoil\":%.1f,\"wt\":%.0f}\n",
           kept, freq, mean, pass, recoil, wt_kg);
}
