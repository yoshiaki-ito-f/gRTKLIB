/* RTKLIB EX の RTCM3 の符号化の正解データを作る。EX のソースは変更しない。
 *
 * 使い方: rtcm3_encode synthetic <エポック数>
 *         rtcm3_encode rtcm3|binex <記録したファイル> <エポック数の上限>
 *
 * 1行に1件の JSON を標準出力に書く。In は符号化する値、Out はメッセージごとのバイト列(16進)。
 * EX の出力が正しくないか、実行ごとに変わるメッセージは、Out を "skip" にする。
 */
#include "rtklib.h"
#include <ctype.h>

static void capture(const uint8_t *buff, int n);
#define strwrite(str,buff,n) capture(buff,n)
#include "streamsvr.c" /* 内部の関数で、MSM の分割と値の受け渡しをする */
#undef strwrite

static rtcm_t out;
static int nout,skip_phase,skip_sbas,reset;

static unsigned getu(const uint8_t *b, int pos, int len) { return getbitu(b,pos,len); }

/* 信号が64個ちょうどだと、EX は最後の1つを書かず、初期化していない値を出す */
static int full_msm(const uint8_t *b)
{
    int i,nsat=0,nsig=0,n=0,type=getu(b,24,12);
    if (type<1071||type>1137) return 0;
    for (i=0;i<64;i++) nsat+=getu(b,24+73+i,1);
    for (i=0;i<32;i++) nsig+=getu(b,24+137+i,1);
    for (i=0;i<nsat*nsig&&i<64;i++) n+=getu(b,24+169+i,1);
    return n>=64;
}
/* 位相が擬似距離より750波長以上小さいと、EX は20ビットに入らない値を書くことがある */
static int over_phase(int type)
{
    int i,j,sys,prn;
    if (type>1012) return 0;
    for (i=0;i<out.obs.n;i++) {
        const obsd_t *d=out.obs.data+i;
        sys=satsys(d->sat,&prn);
        if (type<1009?sys!=SYS_GPS&&sys!=SYS_SBS:sys!=SYS_GLO) continue;
        double unit=type<1009?299792.458:599584.916,amb=floor(d->P[0]/unit);
        double pr=floor((d->P[0]-amb*unit)/0.02+0.5)*0.02+amb*unit;
        int fcn=sys==SYS_GLO?out.nav.glo_fcn[prn-1]-8:0;
        for (j=0;j<(type==1001||type==1002||type==1009||type==1010?1:2);j++) {
            double lam=CLIGHT/(sys==SYS_GLO?(j?FREQ2_GLO+DFRQ2_GLO*fcn:FREQ1_GLO+DFRQ1_GLO*fcn):(j?FREQL2:FREQL1));
            if (d->P[0]==0.0||d->L[j]==0.0||!d->code[j]) continue;
            if ((fmod(d->L[j]-pr/lam+750.0,1500.0)-750.0)*lam/0.0005<-524287.0) return 1;
        }
    }
    return 0;
}
static void capture(const uint8_t *buff, int n)
{
    int i,type=getu(buff,24,12);
    printf("%s\"",nout++?",":"");
    /* 位相だけが無い信号では、EX は正しくない位相を書く。SBAS の L5 は、L2 として書く */
    if (full_msm(buff)||over_phase(type)||(type>1070&&type<1138&&type%10!=1&&skip_phase)||((type==1003||type==1004)&&skip_sbas)) printf("skip");
    else for (i=0;i<n;i++) printf("%02x",buff[i]);
    printf("\"");
    memset(out.buff,0,sizeof(out.buff)); /* 1041 の予備のビットに、前のメッセージが残る */
}
static void gen(int msg, int sync)
{
    if (gen_rtcm3(&out,msg,0,sync)) capture(out.buff,out.nbyte);
}
static void ptime(const char *name, gtime_t t) { printf("\"%s\":{\"Time\":%lld,\"Sec\":\"%a\"}",name,(long long)t.time,t.sec); }
static void pvec(const char *name, const double *v, int n)
{
    int i;
    printf(",\"%s\":[",name);
    for (i=0;i<n;i++) printf("%s\"%a\"",i?",":"",v[i]);
    printf("]");
}
static void pstr(const char *name, const char *s)
{
    printf(",\"%s\":\"",name);
    for (;*s;s++) if (*s=='"'||*s=='\\'||!isprint((unsigned char)*s)) printf("\\u%04x",(unsigned char)*s); else putchar(*s);
    printf("\"");
}
static void head(const char *kind) { printf("{\"In\":{\"Kind\":\"%s\",\"Station\":%d,",kind,out.staid); ptime("Time",out.time); nout=0; }
static void tail(void) { printf("]}\n"); }

static const int obsmsgs[]={1001,1002,1003,1004,1009,1010,1011,1012};

static void put_obs(int epoch)
{
    char id[16];
    int i,j,k,form,prn,sys,msgs[16],n=0;

    skip_phase=skip_sbas=0;
    head("obs");
    printf(",\"Reset\":%s,\"Obs\":[",reset?"true":"false");
    reset=0;
    for (i=0;i<out.obs.n;i++) {
        obsd_t *d=out.obs.data+i;
        sys=satsys(d->sat,&prn);
        satno2id(d->sat,id);
        printf("%s{\"Sat\":\"%s\",\"FCN\":%d,",i?",":"",id,sys==SYS_GLO?out.nav.glo_fcn[prn-1]:0);
        ptime("Time",d->time);
        printf(",\"Signal\":[");
        for (j=0;j<NFREQ+NEXOBS;j++) {
            printf("%s[\"%s\",\"%d\",\"%a\",\"%a\",\"%a\",\"%a\"]",j?",":"",code2obs(d->code[j]),d->LLI[j],d->SNR[j],d->L[j],d->P[j],d->D[j]);
            if (d->code[j]&&d->L[j]==0.0&&out.cp[d->sat-1][j]!=0.0) skip_phase=1;
        }
        if (sys==SYS_SBS&&d->code[1]) skip_sbas=1;
        printf("]}");
    }
    /* どの種類も同じ頻度で試す。続けて使う状態があるので、MSM は種類を長めに続ける */
    for (i=0;i<2;i++) msgs[n++]=obsmsgs[(epoch/4+i*4)%8];
    form=epoch/8%7+1;
    for (k=0;k<7;k++) msgs[n++]=1070+k*10+form;
    printf("],\"Msg\":[");
    for (i=0;i<n;i++) printf("%s%d",i?",":"",msgs[i]);
    printf("]},\"Out\":[");
    for (i=0;i<n;i++) {
        if (msgs[i]<1071) gen(msgs[i],i<n-1);
        else write_rtcm3_msm(NULL,&out,msgs[i],i<n-1);
    }
    tail();
}
static void put_eph(void)
{
    char id[16];
    int prn,sys=satsys(out.ephsat,&prn);

    satno2id(out.ephsat,id);
    if (sys==SYS_GLO) {
        geph_t *g=out.nav.geph+prn-1;
        double v[]={g->taun,g->gamn,g->dtaun};
        head("glo");
        printf(",\"Sat\":\"%s\",\"Int\":[%d,%d,%d,%d,%d,%d],",id,g->iode,g->frq,g->svh,g->flags,g->sva,g->age);
        ptime("Toe",g->toe); printf(","); ptime("Tof",g->tof);
        pvec("Pos",g->pos,3); pvec("Vel",g->vel,3); pvec("Acc",g->acc,3); pvec("Value",v,3);
        printf("},\"Out\":["); gen(1020,0);
    }
    else {
        eph_t *e=out.nav.eph+out.ephsat-1+MAXSAT*out.ephset;
        double v[]={e->A,e->e,e->i0,e->OMG0,e->omg,e->M0,e->deln,e->OMGd,e->idot,e->crc,e->crs,e->cuc,e->cus,e->cic,e->cis,
                    e->toes,e->fit,e->f0,e->f1,e->f2,e->tgd[0],e->tgd[1]};
        int msg=sys==SYS_GPS?1019:sys==SYS_QZS?1044:sys==SYS_IRN?1041:sys==SYS_CMP?1042:out.ephset?1045:1046;
        head("eph");
        printf(",\"Sat\":\"%s\",\"Set\":%d,\"Int\":[%d,%d,%d,%d,%d,%d,%d],",id,out.ephset,e->iode,e->iodc,e->sva,e->svh,e->week,e->code,e->flag);
        ptime("Toc",e->toc); pvec("Value",v,22);
        printf(",\"Msg\":[%d%s]},\"Out\":[",msg,msg==1042?",63":"");
        gen(msg,0);
        if (msg==1042) gen(63,0);
    }
    tail();
}
static void put_sta(void)
{
    static const int msgs[]={1005,1006,1007,1008,1033,1230,1013};
    sta_t *s=&out.sta;
    int i;

    head("sta");
    printf(",\"Int\":[%d,%d]",s->antsetup,s->glo_cp_align);
    pvec("Pos",s->pos,3); pvec("Value",&s->hgt,1); pvec("Bias",s->glo_cp_bias,4);
    pstr("Antenna",s->antdes); pstr("AntennaSerial",s->antsno); pstr("Receiver",s->rectype); pstr("Version",s->recver); pstr("Serial",s->recsno);
    printf(",\"Msg\":["); for (i=0;i<7;i++) printf("%s%d",i?",":"",msgs[i]);
    printf("],\"List\":["); for (i=0;i<out.nmsg;i++) printf("%s[\"%d\",\"%a\"]",i?",":"",out.msgs[i],out.tint[i]);
    printf("]},\"Out\":[");
    for (i=0;i<7;i++) gen(msgs[i],0);
    tail();
}
/* 乱数で作った値 ------------------------------------------------------------*/
static uint64_t seed=1;
static double rnd(void)
{
    seed=seed*6364136223846793005ULL+1442695040888963407ULL;
    return (double)(seed>>33)/2147483648.0;
}
static double rs(double a) { return (rnd()*2.0-1.0)*a; }
static int ri(int n) { return (int)(rnd()*n); }

static const struct { int sys,nsat; const char *codes[3]; } sets[]={
    {SYS_GPS,10,{"1C 2W 5Q 1L 2L","1P 2P 5X 1X 2X 1S 2S",NULL}},
    {SYS_GLO, 9,{"1C 2C 3X 1P 2P","1P 2P 3I 4A 6A 4B 6B","1C 2C 3Q 4X 6X"}},
    {SYS_GAL, 9,{"1C 5Q 7Q 6C 8Q 1A 6A","1X 5X 7X 6X 8X 1B 6B","1Z 5I 7I 6Z 8I"}},
    {SYS_QZS, 5,{"1C 2L 5Q 6L 1L 1Z 1E","1X 2X 5X 6X 1B 6S 5P","1S 2S 5I 6E 6Z 5D 5Z"}},
    {SYS_SBS, 4,{"1C - 5Q","1C - 5X","1C - 5I"}},
    {SYS_CMP,15,{"2I 7I 5P 6I 1P 8X 1D","2X 7X 5X 6X 1X 8D 1S","2Q 7Q 5D 6Q 7D 7P 7Z"}},
    {SYS_IRN, 6,{"5A 9A 1D","5B 9B 1P","5C 9C 1X"}},
};
/* 1つの系の信号の組は、長めの期間ごとに変える。観測の欄の番号と信号の対応は変えない */
static void synthetic_obs(int epoch)
{
    reset=epoch%56==0;
    static double base[MAXSAT],bias[MAXSAT][NFREQ+NEXOBS];
    static int code[MAXSAT][NFREQ+NEXOBS];
    static int lack[MAXSAT],began;
    static obsd_t data[MAXOBS];
    gtime_t t0=epoch2time((double[]){2026,8,5,23,0,0});
    int i,j,k,n=0,set=epoch/56%3;

    if (!began) { began=1; out.time=t0; for (i=0;i<MAXSAT;i++) base[i]=1.9e7+rnd()*2.1e7; }
    else out.time=timeadd(out.time,epoch%56==0?600.0:epoch%56<20?0.02:epoch%56<50?1.0:301.0);
    for (i=0;i<7;i++) for (k=0;k<sets[i].nsat;k++) {
        int prn=sets[i].sys==SYS_QZS?193+k:sets[i].sys==SYS_SBS?120+k*3:1+k*2;
        int sat=satno(sets[i].sys,prn),fcn=k%13-7;
        char buff[64],*p,*q;
        if (!sat) continue;
        if (epoch%56==0) { /* 新しい組 */
            memset(code[sat-1],0,sizeof(code[0]));
            /* 同じ信号番号になる組は、別の衛星に分ける */
            strcpy(buff,sets[i].codes[set]?sets[i].codes[set]:k%3==0?"1W 2Y 5I":k%3==1?"1Y 2D 5I 1S":"1N 2N 5I 1L");
            for (p=strtok_r(buff," ",&q),j=0;p&&j<NFREQ+NEXOBS;p=strtok_r(NULL," ",&q),j++) code[sat-1][j]=obs2code(p);
            memset(bias[sat-1],0,sizeof(bias[0])); /* 初めて現れる信号は、追尾が途切れたとする */
            memset(out.cp[sat-1],0,sizeof(out.cp[0])); memset(out.lltime[sat-1],0,sizeof(out.lltime[0]));
            lack[sat-1]=ri(8)==0;
        }
        if (ri(12)==0) continue; /* 見えない */
        obsd_t *d=data+n++;
        memset(d,0,sizeof(*d));
        d->time=out.time; d->sat=sat; d->rcv=1;
        if (sets[i].sys==SYS_GLO) out.nav.glo_fcn[prn-1]=k==8?0:fcn+8;
        base[sat-1]+=rs(300.0);
        double rate=rs(k==3?9000.0:900.0);
        for (j=0;j<NFREQ+NEXOBS;j++) {
            if (!code[sat-1][j]||ri(10)==0) continue;
            double f=code2freq(sets[i].sys,code[sat-1][j],fcn),pr=base[sat-1]+rs(j==2&&k==1?400.0:20.0);
            int slip=ri(25)==0||bias[sat-1][j]==0.0;
            if (slip) bias[sat-1][j]=floor(rs(ri(2)?3.0:1e6)+0.5);
            d->code[j]=code[sat-1][j];
            d->P[j]=ri(20)==0?0.0:pr;
            d->L[j]=lack[sat-1]||f==0.0?0.0:(base[sat-1]+rs(5.0))*f/CLIGHT+bias[sat-1][j];
            d->D[j]=ri(20)==0?0.0:(float)(-(rate+rs(ri(20)?1.0:2.0))*f/CLIGHT);
            d->SNR[j]=(float)(ri(60000)*0.001);
            d->LLI[j]=(slip?1:0)|(ri(15)==0?2:0);
        }
    }
    out.obs.data=data; out.obs.n=n;
}
static void synthetic_eph(int k)
{
    static const int sys[]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_GAL,SYS_QZS,SYS_CMP,SYS_IRN};
    int i,s=sys[k%7],prn=s==SYS_QZS?193+ri(7):s==SYS_IRN?1+ri(7):1+ri(24),sat=satno(s,prn);
    int set=k%7==3;
    gtime_t t=timeadd(out.time,ri(100)*900.0);

    if (!sat) return;
    out.ephsat=sat; out.ephset=set;
    if (s==SYS_GLO) {
        geph_t *g=out.nav.geph+prn-1;
        memset(g,0,sizeof(*g));
        g->sat=sat; g->frq=ri(14)-7; g->iode=ri(96); g->svh=ri(16); g->flags=ri(512); g->sva=ri(16); g->age=ri(32);
        g->toe=utc2gpst(timeadd(epoch2time((double[]){2026,1+ri(12),5,0,0,0}),ri(96)*900.0));
        g->tof=timeadd(g->toe,-ri(60)*30.0);
        for (i=0;i<3;i++) { g->pos[i]=rs(2.6e7); g->vel[i]=rs(3.6e3); g->acc[i]=rs(9e-6)*1.4; }
        g->taun=rs(1e-3); g->gamn=rs(9e-10); g->dtaun=rs(1.3e-8);
        put_eph();
        memset(g,0,sizeof(*g)); /* 観測では glo_fcn を使わせる */
        return;
    }
    eph_t *e=out.nav.eph+sat-1+MAXSAT*set;
    memset(e,0,sizeof(*e));
    e->sat=sat; e->iode=ri(s==SYS_CMP?32:s==SYS_GAL?1024:256); e->iodc=ri(s==SYS_CMP?32:1024); e->sva=ri(16);
    e->svh=ri(s==SYS_CMP?2:s==SYS_GAL?512:s==SYS_IRN?4:64); e->code=ri(4); e->flag=ri(2); e->fit=ri(7);
    if (s==SYS_CMP) { e->toes=ri(75600)*8.0; time2bdt(gpst2bdt(t),&e->week); e->toc=bdt2gpst(bdt2time(e->week,ri(75600)*8.0)); }
    else { double u=s==SYS_GAL?60.0:16.0; e->toes=ri((int)(604800/u))*u; time2gpst(t,&e->week); e->toc=gpst2time(e->week,ri((int)(604800/u))*u); }
    e->A=pow(5000.0+rnd()*1500.0,2.0); e->e=rnd()*0.4; e->i0=rs(PI); e->OMG0=rs(PI); e->omg=rs(PI); e->M0=rs(PI);
    e->deln=rs(1e-8); e->OMGd=rs(3e-8); e->idot=rs(2e-9); e->crc=rs(900.0); e->crs=rs(900.0);
    e->cuc=rs(2e-5); e->cus=rs(2e-5); e->cic=rs(2e-5); e->cis=rs(2e-5);
    e->f0=rs(9e-4); e->f1=rs(1e-9); e->f2=rs(s==SYS_GAL?5e-17:s==SYS_CMP?1e-17:1e-15);
    e->tgd[0]=rs(5e-8); e->tgd[1]=rs(5e-8);
    put_eph();
}
static void synthetic_sta(int k)
{
    sta_t *s=&out.sta;
    int i;
    memset(s,0,sizeof(*s));
    out.staid=ri(4096);
    /* EX は 0.1 mm 未満を切り捨てるので、四捨五入と同じになる値だけを使う */
    for (i=0;i<3;i++) s->pos[i]=(floor(rs(6.4e10))+0.25)*0.0001;
    s->hgt=k%5==0?rs(20.0):rnd()*6.5;
    s->antsetup=ri(256); s->glo_cp_align=ri(2);
    for (i=0;i<4;i++) s->glo_cp_bias[i]=rs(ri(4)?500.0:900.0);
    snprintf(s->antdes,MAXANT,"%.*s",ri(45),"TRM59800.00     SCIS and a very long name...");
    snprintf(s->antsno,MAXANT,"%.*s",ri(40),"5137354461 5137354461 5137354461 51373");
    snprintf(s->rectype,MAXANT,"%.*s",ri(20),"TRIMBLE \"ALLOY\"");
    snprintf(s->recver,MAXANT,"%.*s",ri(10),"6.20");
    snprintf(s->recsno,MAXANT,"%.*s",ri(10),"6013R40");
    out.nmsg=ri(5); for (i=0;i<out.nmsg;i++) { out.msgs[i]=1001+ri(230); out.tint[i]=ri(600)*0.1; }
    put_sta();
}
static int from_file(const char *fmt, const char *path, int max)
{
    static strconv_t conv;
    FILE *fp=fopen(path,"rb");
    int c,ret,n=0,bin=!strcmp(fmt,"binex");
    double ep[]={2026,8,5,0,0,0};

    if (!fp||!init_rtcm(&conv.rtcm)||!init_raw(&conv.raw,STRFMT_BINEX)) return 1;
    conv.rtcm.time=conv.raw.time=epoch2time(ep); /* 週を決めるための、おおよその時刻 */
    strcpy(conv.rtcm.opt,"-EPHALL"); strcpy(conv.raw.opt,"-EPHALL");
    while (n<max&&(c=fgetc(fp))!=EOF) {
        if (bin) { ret=input_raw(&conv.raw,STRFMT_BINEX,(uint8_t)c); raw2rtcm(&out,&conv.raw,ret); }
        else { ret=input_rtcm3(&conv.rtcm,(uint8_t)c); rtcm2rtcm(&out,&conv.rtcm,ret,0); }
        if (ret==1) put_obs(n++);
        else if (ret==2) put_eph();
        else if (ret==5) put_sta();
    }
    fclose(fp);
    return 0;
}
int main(int argc, char **argv)
{
    int i,n;
    if (!init_rtcm(&out)) return 1;
    if (argc>=4) return from_file(argv[1],argv[2],atoi(argv[3]));
    if (argc<3) return 2;
    out.staid=1234;
    for (i=0,n=atoi(argv[2]);i<n;i++) {
        synthetic_obs(i); put_obs(i);
        synthetic_eph(i);
        if (i%4==0) synthetic_sta(i);
    }
    return 0;
}
