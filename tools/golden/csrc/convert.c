/* RTKLIB EX の形式の変換(streamsvr.c)の正解データを作る。EX のソースは変更しない。
 *
 * 使い方: convert rtcm3|binex <記録したファイル> <読む長さ> <局の番号> <メッセージ> > 出力
 *
 * 計算機の時計を、観測の時刻に差し替える。1バイトずつ渡すので、Go 版の -virtual と同じ時期に送る。
 */
#include "rtklib.h"

static uint32_t fake_tick(void);
static void capture(const uint8_t *buff, int n) { fwrite(buff,1,n,stdout); }
#define strwrite(str,buff,n) capture(buff,n)
#define tickget() fake_tick()
#include "streamsvr.c"
#undef strwrite
#undef tickget

static strconv_t *conv;
static gtime_t first;

static uint32_t fake_tick(void)
{
    if (!conv||conv->out.obs.n<=0) return 0;
    if (!first.time) first=conv->out.obs.data[conv->out.obs.n-1].time;
    return (uint32_t)floor(timediff(conv->out.obs.data[conv->out.obs.n-1].time,first)*1000.0+0.5);
}
int main(int argc, char **argv)
{
    static const int last[][2]={{1019,SYS_GPS},{1020,SYS_GLO},{1041,SYS_IRN},{1042,SYS_CMP},{63,SYS_CMP},{1044,SYS_QZS},{1045,SYS_GAL},{1046,SYS_GAL}};
    double ep[]={2026,8,5,0,0,0};
    FILE *fp;
    uint8_t b;
    int i,j,k,c,fmt;
    long n;

    if (argc<6||!(fp=fopen(argv[2],"rb"))) return 2;
    fmt=!strcmp(argv[1],"binex")?STRFMT_BINEX:STRFMT_RTCM3;
    k=atoi(argv[4]);
    if (!(conv=strconvnew(fmt,STRFMT_RTCM3,argv[5],k,k!=0,""))) return 1;
    conv->rtcm.time=conv->raw.time=epoch2time(ep);
    /* EX は、PRN 1 の暦が無いと、始めの1回を送らない。Go 版と同じく、暦のある最初の衛星から始める */
    for (i=0;i<conv->out.nmsg;i++) for (j=0;j<8;j++) if (conv->out.msgs[i]==last[j][0]) {
        for (k=MAXSAT;k>0&&satsys(k,NULL)!=last[j][1];k--) ;
        conv->ephsat[i]=k;
    }
    sta_t *s=&conv->out.sta;
    strcpy(s->antdes,"TRM59800.00     SCIS"); strcpy(s->antsno,"51373"); s->antsetup=3;
    strcpy(s->rectype,"ALLOY"); strcpy(s->recver,"6.20"); strcpy(s->recsno,"R40");
    s->pos[0]=-3957234.567775; s->pos[1]=3310201.123425; s->pos[2]=3737911.000025;
    for (n=atol(argv[3]);n>0&&(c=fgetc(fp))!=EOF;n--) { b=(uint8_t)c; strconv(NULL,conv,&b,1); }
    fclose(fp);
    return 0;
}
