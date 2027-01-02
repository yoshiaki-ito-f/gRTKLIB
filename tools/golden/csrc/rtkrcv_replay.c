/* MALIB の rtkrcv を、時刻タグ付きのファイルで、決まった順に実行する。
 *
 * rtkrcv は、計算機の時計で入力を読むため、実行のたびに補正と観測の順が変わり、結果も変わる。この
 * プログラムは、記録した時刻の順(同じなら入力の番号の順)に1バイトずつ渡し、エポックがそろうたびに
 * 測位する。MALIB のソースは変えずに取り込み、受信のループだけを置き換える。
 *
 * 使い方: rtkrcv_replay 設定ファイル
 */
#include <pthread.h>
static int no_thread(pthread_t *t, const pthread_attr_t *a, void *(*f)(void *), void *arg)
{
    (void)t; (void)a; (void)f; (void)arg;
    return 0;
}
#define pthread_create(t,a,f,arg) no_thread(t,a,f,arg)
#include "rtksvr.c"
#define main rtkrcv_main
#undef SQRT
#include "rtkrcv.c"
#undef main
#undef pthread_create

typedef struct {
    FILE *fp,*tag;
    gtime_t start;       /* 記録を始めた時刻 */
    uint32_t tick0;      /* そのときの計算機の時計 */
    long offset;         /* 入力1の記録の始まりとの差 (ms) */
    long tick,pos,until; /* 次のデータの時刻、読んだ位置、読める位置 */
    int live;
} rec_t;

/* 次の記録を読む */
static void next_rec(rec_t *r)
{
    uint32_t v[2];

    while (r->pos>=r->until) {
        if (fread(v,4,2,r->tag)<2) {r->live=0; return;}
        /* 時刻が戻る記録は、rtkrcv と同じくすぐに読む */
        if ((long)v[0]+r->offset>r->tick) r->tick=(long)v[0]+r->offset;
        r->until=v[1];
    }
}
static int open_rec(rec_t *r, const char *path)
{
    char file[1024],tag[1100],*p,head[61]="";
    uint32_t t;

    strcpy(file,path);
    if ((p=strstr(file,"::"))) *p='\0';
    sprintf(tag,"%s.tag",file);
    if (!(r->fp=fopen(file,"rb"))||!(r->tag=fopen(tag,"rb"))) return 0;
    if (fread(head,1,60,r->tag)<60||fread(&r->tick0,4,1,r->tag)<1||
        fread(&t,4,1,r->tag)<1||fread(&r->start.sec,8,1,r->tag)<1) return 0;
    r->start.time=t;
    r->live=1;
    return 1;
}
/* 受信のループのうち、解読した後の部分。rtksvrthread と同じ計算をする */
static void position(rtksvr_t *svr, int index)
{
    static obsd_t data[MAXOBS*2];
    obs_t obs;
    sol_t sol={{0}};
    char msg[128];
    int i,j;

    if (index==1&&svr->rtk.opt.refpos==POSOPT_SINGLE) {
        if ((svr->rtk.opt.maxaveep<=0||svr->nave<svr->rtk.opt.maxaveep)&&
            pntpos(svr->obs[1][0].data,svr->obs[1][0].n,&svr->nav,
                   &svr->rtk.opt,&sol,NULL,NULL,msg)) {
            svr->nave++;
            for (i=0;i<3;i++) {
                svr->rb_ave[i]+=(sol.rr[i]-svr->rb_ave[i])/svr->nave;
            }
        }
        for (i=0;i<3;i++) svr->rtk.opt.rb[i]=svr->rb_ave[i];
    }
    if (index!=0||svr->obs[0][0].n<=0) return;
    obs.data=data; obs.n=0;
    for (j=0;j<svr->obs[0][0].n&&obs.n<MAXOBS*2;j++) obs.data[obs.n++]=svr->obs[0][0].data[j];
    for (j=0;j<svr->obs[1][0].n&&obs.n<MAXOBS*2;j++) obs.data[obs.n++]=svr->obs[1][0].data[j];
    if (timediff(obs.data[0].time,svr->rtk.sol.time)<svr->rtk.opt.tint/2.0) return;
    if (rtkpos(&svr->rtk,obs.data,obs.n,0,&svr->nav)) {
        for (j=0;j<6;j++) svr->rtk.prev_qr[j]=svr->rtk.sol.qr[j];
    }
    if (svr->rtk.sol.stat!=SOLQ_NONE) writesol(svr,0);
}
int main(int argc, char **argv)
{
    static rec_t rec[NSTRIN];
    gtime_t now;
    int i,k,c,type[NSTRIN],first=-1;

    if (argc<2) {fprintf(stderr,"usage: rtkrcv_replay conf\n"); return 1;}
    rtksvrinit(&svr);
    strinit(&moni);
    resetsysopts();
    if (!loadopts(argv[1],rcvopts)||!loadopts(argv[1],sysopts)) return 1;
    getsysopts(&prcopt,solopt,&filopt);
    for (i=0;i<NSTRIN;i++) { /* 入力は自分で読む */
        type[i]=strtype[i];
        strtype[i]=STR_NONE;
        if (type[i]==STR_NONE) continue;
        if (type[i]!=STR_FILE||!open_rec(rec+i,strpath[i])) {
            fprintf(stderr,"input open error: %s\n",strpath[i]);
            return 1;
        }
        if (first<0) first=i;
        rec[i].offset=(long)(int)(rec[i].tick0-rec[first].tick0);
    }
    if (first<0) return 1;
    timeset(gpst2utc(rec[first].start));
    if (!startsvr(NULL)) {fprintf(stderr,"start error\n"); return 1;}
    for (i=0;i<NSTRIN;i++) {
        svr.raw[i].time=svr.rtcm[i].time=rec[i].fp?rec[i].start:rec[first].start;
        if (rec[i].fp) next_rec(rec+i);
    }
    for (;;) {
        for (i=0,k=-1;i<NSTRIN;i++) {
            if (rec[i].live&&(k<0||rec[i].tick<rec[k].tick)) k=i;
        }
        if (k<0) break;
        now=timeadd(rec[first].start,rec[k].tick*0.001);
        timeset(gpst2utc(now));
        while (rec[k].pos<rec[k].until) {
            if ((c=fgetc(rec[k].fp))==EOF) {rec[k].live=0; break;}
            rec[k].pos++;
            svr.buff[k][0]=(uint8_t)c;
            svr.nb[k]=1;
            if (decoderaw(&svr,k)>0) position(&svr,k);
        }
        if (rec[k].live) next_rec(rec+k);
    }
    for (i=0;i<MAXSTRRTK;i++) strclose(svr.stream+i);
    for (i=0;i<NSTRIN;i++) { /* 受けたデータの数。最後は誤り */
        fprintf(stderr,"input%d:",i+1);
        for (k=0;k<10;k++) fprintf(stderr," %u",svr.nmsg[i][k]);
        fprintf(stderr,"\n");
    }
    return 0;
}
