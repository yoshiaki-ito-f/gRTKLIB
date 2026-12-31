/* 関数単位の正解データ。1関数1ファイルのJSON Lines(1行に in と out)。
 * 実数は%aの16進浮動小数点の文字列、行列は列優先の1次元配列。
 * 使い方: func_golden <出力フォルダ>
 * 入力はすべてこのファイル内で決まる(乱数は固定種の自作)。 */
#include <stdarg.h>
#include "rtklib.h"
extern int showmsg(const char *f,...){(void)f;return 0;}
extern void settspan(gtime_t a,gtime_t b){(void)a;(void)b;}
extern void settime(gtime_t t){(void)t;}

static const char *dir; static FILE *fp; static int first;
static void op(const char *name){char p[1024]; if(fp)fclose(fp); snprintf(p,sizeof p,"%s/%s.jsonl",dir,name); if(!(fp=fopen(p,"w"))){perror(p);exit(1);}}
static void key(const char *k){fprintf(fp,"%s\"%s\":",first?"":",",k); first=0;}
static void in_(void){fprintf(fp,"{\"in\":{"); first=1;}
static void out_(void){fprintf(fp,"},\"out\":{"); first=1;}
static void end_(void){fprintf(fp,"}}\n");}
static void I(const char *k,long long v){key(k); fprintf(fp,"%lld",v);}
static void D(const char *k,double v){key(k); fprintf(fp,"\"%a\"",v);}
static void A(const char *k,const double *v,int n){int i; key(k); fputc('[',fp); for(i=0;i<n;i++)fprintf(fp,"%s\"%a\"",i?",":"",v[i]); fputc(']',fp);}
static void S(const char *k,const char *s){key(k); fputc('"',fp); for(;*s;s++){unsigned char c=*s; if(c=='"'||c=='\\')fprintf(fp,"\\%c",c); else if(c<32||c>126)fprintf(fp,"\\u%04x",c); else fputc(c,fp);} fputc('"',fp);}
static void T(const char *k,gtime_t t){key(k); fprintf(fp,"{\"time\":%lld,\"sec\":\"%a\"}",(long long)t.time,t.sec);}

static uint64_t rs_=88172645463325252ULL;
static double U(void){rs_^=rs_<<13; rs_^=rs_>>7; rs_^=rs_<<17; return (double)(rs_>>11)/9007199254740992.0;}
static double R(double a,double b){return a+(b-a)*U();}
static void rnd(double *x,int n,double a,double b){int i; for(i=0;i<n;i++)x[i]=R(a,b);}
static void spd(double *P,int n,double s){double *B=mat(n,n); int i; rnd(B,n*n,-1,1); matmul("NT",n,n,n,s,B,B,0,P); for(i=0;i<n;i++)P[i+i*n]+=s; free(B);}

/* ---- 時刻 ---- */
static gtime_t ts_[400]; static int nt;
static void mktimes(void)
{
    static const double e[][6]={{1970,1,1,0,0,0},{1980,1,6,0,0,0},{1980,1,5,23,59,59.5},{1999,8,22,0,0,0},{1999,8,21,23,59,47},{2000,1,1,12,0,0},
        {2000,2,29,23,59,59.999999},{2006,1,1,0,0,0},{2004,12,31,0,0,0},{2024,2,29,12,34,56.789},{2024,8,22,11,0,0},{2024,12,31,23,59,59.9999999999},
        {2026,8,5,0,0,0},{2026,8,8,23,59,59.9995},{2026,8,9,0,0,0},{2037,12,31,23,59,59},{2038,1,19,3,14,8},{2099,12,31,23,59,59.25},{2019,4,7,0,0,0}};
    static const double leap[][3]={{1981,7,1},{1982,7,1},{1983,7,1},{1985,7,1},{1988,1,1},{1990,1,1},{1991,1,1},{1992,7,1},{1993,7,1},{1994,7,1},
        {1996,1,1},{1997,7,1},{1999,1,1},{2006,1,1},{2009,1,1},{2012,7,1},{2015,7,1},{2017,1,1}};
    int i,j; double ep[6]={0};
    for(i=0;i<(int)(sizeof e/sizeof*e);i++) ts_[nt++]=epoch2time(e[i]);
    for(i=0;i<18;i++){ for(j=0;j<3;j++)ep[j]=leap[i][j]; for(j=-2;j<=20;j+=(j<2||j>14)?1:4) ts_[nt++]=timeadd(epoch2time(ep),j-0.5*(j&1)); }
    for(i=0;i<40;i++) ts_[nt++]=timeadd(epoch2time(e[1]),floor(R(0,3.8e9))+U());
}
static void times(void)
{
    static const double bad[][6]={{1969,12,31,0,0,0},{2100,1,1,0,0,0},{2024,13,1,0,0,0},{2024,0,1,0,0,0}};
    static const double add[]={0,1,-1,0.5,-0.5,1e-9,-1e-9,86400,-86400,604800.25,-604800.25,18,1e8,-0.1};
    static const char *str[]={"2026/08/05 12:34:56.789","2026 8 5 1 2 3","99 1 2 3 4 5.5","80 1 6 0 0 0","79 1 6 0 0 0","2026 08 05","","abc","2026/08/05 24:00:60"};
    int i,j,w; double ep[6],s; char b[128]; gtime_t t;
    op("epoch2time"); for(i=0;i<4;i++){in_();A("ep",bad[i],6);out_();T("t",epoch2time(bad[i]));end_();}
    for(i=0;i<nt;i++){time2epoch(ts_[i],ep);in_();A("ep",ep,6);out_();T("t",epoch2time(ep));end_();}
#define EACH for(i=0;i<nt;i++)
    op("time2epoch"); EACH{time2epoch(ts_[i],ep);in_();T("t",ts_[i]);out_();A("ep",ep,6);end_();}
#define T2W(f) op(#f); EACH{s=f(ts_[i],&w);in_();T("t",ts_[i]);out_();I("week",w);D("sec",s);end_();}
    T2W(time2gpst) T2W(time2gst) T2W(time2bdt)
#define W2T(f) op(#f); for(i=0;i<60;i++){w=i<4?i*1024:(int)R(0,3000); s=i%6==0?604800.0:i%6==1?0:i%6==2?-1.5:i%6==3?2e9:R(0,604800); in_();I("week",w);D("sec",s);out_();T("t",f(w,s));end_();}
    W2T(gpst2time) W2T(gst2time) W2T(bdt2time)
#define T2T(f) op(#f); EACH{in_();T("t",ts_[i]);out_();T("t",f(ts_[i]));end_();}
    T2T(gpst2utc) T2T(utc2gpst) T2T(gpst2bdt) T2T(bdt2gpst)
    op("timeadd"); EACH for(j=0;j<14;j++) if(i<19||j==i%14){in_();T("t",ts_[i]);D("sec",add[j]);out_();T("t",timeadd(ts_[i],add[j]));end_();}
    op("timediff"); EACH{t=ts_[(i*7+3)%nt];in_();T("t1",ts_[i]);T("t2",t);out_();D("diff",timediff(ts_[i],t));end_();}
    op("utc2gmst"); EACH{s=R(-0.9,0.9);in_();T("t",ts_[i]);D("ut1_utc",s);out_();D("gmst",utc2gmst(ts_[i],s));end_();}
    op("time2doy"); EACH{in_();T("t",ts_[i]);out_();D("doy",time2doy(ts_[i]));end_();}
    op("time2str"); for(i=0;i<nt+8;i++)for(j=-1;j<=13;j++){ if(i<nt)t=ts_[i];else{t=ts_[10];t.time+=59;t.sec=1.0-0.5*pow(10,-(i-nt)*1.5)*(i&1?1.0000001:0.9999);}
        if(i>=19&&i<nt&&j!=i%13)continue; time2str(t,b,j);in_();T("t",t);I("n",j);out_();S("s",b);end_();}
    op("str2time"); for(i=0;i<9;i++)for(j=0;j<3;j++){int r,o=j==1?2:0,n=j==2?10:40;t.time=0;t.sec=0;r=str2time(str[i],o,n,&t);in_();S("s",str[i]);I("i",o);I("n",n);out_();I("stat",r);T("t",t);end_();}
}
/* ---- 座標 ---- */
static const double PLH[][3]={{0,0,0},{90,0,0},{-90,0,0},{90,123,45.6},{0,180,10},{0,-180,10},{0,90,-50},{36.068742145,140.12834691,112.5059},
    {-35.399197083,148.980001183,665.4044},{39.1351,141.1328,117.2},{89.9999999,10,0},{-89.9999999,-170,1e3},{45,-45,2.02e7},{1e-9,1e-9,1},{35,135,-6e6}};
static void coords(void)
{
    double pos[3],r[3],e[3],o[3],E[9],P[9],Q[9],dms[3],azel[2*40],dop[4],rs[3]; int i,j,k,n;
    static const double xyz[][3]={{0,0,0},{0,0,1},{0,0,6356752.3142},{0,0,-6356752.3142},{6378137,0,0},{-6378137,0,0},{0,6378137,0},{1e-13,0,6e6},{1,1,1},{2.6e7,1e6,-3e6}};
    static const double dg[]={0,1,-1,59.999999999,-0.5,179.9999999999,35.123456789,-140.987654321,0.0166666666666,1e-12,89.99999999999};
    int np=sizeof PLH/sizeof*PLH;
#define POS(i) (pos[0]=PLH[i][0]*D2R,pos[1]=PLH[i][1]*D2R,pos[2]=PLH[i][2])
    op("pos2ecef"); for(i=0;i<np+40;i++){ if(i<np)POS(i);else{pos[0]=R(-PI/2,PI/2);pos[1]=R(-PI,PI);pos[2]=R(-1e4,1e4);} pos2ecef(pos,r);in_();A("pos",pos,3);out_();A("r",r,3);end_();}
    op("ecef2pos"); for(i=0;i<10+np+40;i++){ if(i<10)matcpy(r,xyz[i],3,1);else if(i<10+np){POS(i-10);pos2ecef(pos,r);}else rnd(r,3,-7e6,7e6); ecef2pos(r,pos);in_();A("r",r,3);out_();A("pos",pos,3);end_();}
    op("xyz2enu"); for(i=0;i<np;i++){POS(i);xyz2enu(pos,E);in_();A("pos",pos,3);out_();A("E",E,9);end_();}
    op("ecef2enu"); for(i=0;i<np*3;i++){POS(i%np);rnd(r,3,-1e5,1e5);ecef2enu(pos,r,e);in_();A("pos",pos,3);A("r",r,3);out_();A("e",e,3);end_();}
    op("enu2ecef"); for(i=0;i<np*3;i++){POS(i%np);rnd(e,3,-1e5,1e5);enu2ecef(pos,e,r);in_();A("pos",pos,3);A("e",e,3);out_();A("r",r,3);end_();}
    op("covenu"); for(i=0;i<np;i++){POS(i);spd(P,3,1);covenu(pos,P,Q);in_();A("pos",pos,3);A("P",P,9);out_();A("Q",Q,9);end_();}
    op("covecef"); for(i=0;i<np;i++){POS(i);spd(Q,3,1);covecef(pos,Q,P);in_();A("pos",pos,3);A("Q",Q,9);out_();A("P",P,9);end_();}
    op("deg2dms"); for(i=0;i<11;i++)for(j=0;j<=9;j++){deg2dms(dg[i],dms,j);in_();D("deg",dg[i]);I("ndec",j);out_();A("dms",dms,3);end_();}
    op("dms2deg"); for(i=0;i<30;i++){dms[0]=floor(R(-180,180));dms[1]=floor(R(0,60));dms[2]=R(0,60);if(i==0)dms[0]=-0.0;in_();A("dms",dms,3);out_();D("deg",dms2deg(dms));end_();}
    op("eci2ecef"); for(i=0;i<nt;i++){double erp[5]={R(-3e-6,3e-6),R(-3e-6,3e-6),R(-.9,.9),R(-1e-3,1e-3),0},g; if(i&&i%3==0)erp[0]=erp[1]=erp[2]=erp[3]=0;
        if(i&&fabs(timediff(ts_[i],ts_[i-1]))<0.011)continue; eci2ecef(ts_[i],erp,E,&g);in_();T("tutc",ts_[i]);A("erpv",erp,4);out_();A("U",E,9);D("gmst",g);end_();}
    op("sunmoonpos"); for(i=0;i<nt;i+=2){double erp[5]={1e-6,2e-6,-0.1,0,0},sun[3],moon[3],g; if(i&&fabs(timediff(ts_[i],ts_[i-2]))<0.02)continue;
        sunmoonpos(ts_[i],erp,sun,moon,&g);in_();T("tutc",ts_[i]);A("erpv",erp,4);out_();A("rsun",sun,3);A("rmoon",moon,3);D("gmst",g);end_();}
    op("geodist"); for(i=0;i<np+20;i++){POS(i%np);pos2ecef(pos,r);rnd(rs,3,-2.6e7,2.6e7);if(i==0)rnd(rs,3,-1e6,1e6); double d=geodist(rs,r,e);in_();A("rs",rs,3);A("rr",r,3);out_();D("r",d);if(d>0)A("e",e,3);end_();}
    op("satazel"); for(i=0;i<np*6;i++){POS(i%np);rnd(e,3,-1,1);if(i%6==4){double u[3]={0,0,1};enu2ecef(pos,u,e);} if(i%6==5){double u[3]={R(-1,1),R(-1,1),R(-.05,.05)};enu2ecef(pos,u,e);} n=(int)0; {double nn=norm(e,3);for(k=0;k<3;k++)e[k]/=nn;} double el=satazel(pos,e,o);in_();A("pos",pos,3);A("e",e,3);out_();D("el",el);A("azel",o,2);end_();}
    op("dops"); for(i=0;i<40;i++){n=i<8?i:(int)R(4,40);for(j=0;j<n;j++){azel[j*2]=R(0,2*PI);azel[j*2+1]=R(i%4==0?-0.2:0.0,PI/2);} double m=i%3*10*D2R; dops(n,azel,m,dop);in_();I("ns",n);A("azel",azel,2*n);D("elmin",m);out_();A("dop",dop,4);end_();}
    op("geoidh"); for(i=0;i<np+100;i++){if(i<np)POS(i);else{pos[0]=R(-PI/2,PI/2);pos[1]=R(-PI,PI);pos[2]=0;}in_();A("pos",pos,3);out_();D("h",geoidh(pos));end_();}
}
/* ---- 行列 ---- */
static void mats(void)
{
    static const char *tr[]={"NN","NT","TN","TT"}; static const int sz[]={1,2,3,5,8,13,30};
    int i,j,k,n,m,l,info; double *a,*b,*c,*d,*e,*f;
    op("matmul"); for(i=0;i<4;i++)for(j=0;j<18;j++){n=1+(int)R(0,7);k=1+(int)R(0,7);m=1+(int)R(0,7);if(j==17){n=20;k=15;m=25;}
        double al=j%3==0?1:j%3==1?-1:R(-2,2),be=j%4==0?0:j%4==1?1:R(-2,2); a=mat(n,m);b=mat(m,k);c=mat(n,k);rnd(a,n*m,-10,10);rnd(b,m*k,-10,10);rnd(c,n*k,-10,10);if(j%5==0)a[0]=0;
        in_();S("tr",tr[i]);I("n",n);I("k",k);I("m",m);D("alpha",al);A("A",a,n*m);A("B",b,m*k);D("beta",be);A("C",c,n*k);matmul(tr[i],n,k,m,al,a,b,be,c);out_();A("C",c,n*k);end_();free(a);free(b);free(c);}
    op("matinv"); for(i=0;i<7;i++)for(j=0;j<4;j++){n=sz[i];a=mat(n,n);if(j==0)rnd(a,n*n,-1,1);else spd(a,n,j==1?1:j==2?1e-6:1e6);
        if(j==3&&n>1)for(k=0;k<n;k++)a[k+n]=a[k]; in_();I("n",n);A("A",a,n*n);info=matinv(a,n);out_();I("info",info);if(!info)A("A",a,n*n);end_();free(a);}
    op("solve"); for(i=0;i<7;i++)for(j=0;j<4;j++){n=sz[i];m=j%2?3:1;a=mat(n,n);b=mat(n,m);c=mat(n,m);rnd(a,n*n,-1,1);rnd(b,n*m,-1,1);
        info=solve(j<2?"N":"T",a,b,n,m,c);in_();S("tr",j<2?"N":"T");I("n",n);I("m",m);A("A",a,n*n);A("Y",b,n*m);out_();I("info",info);if(!info)A("X",c,n*m);end_();free(a);free(b);free(c);}
    op("lsq"); for(i=0;i<20;i++){n=1+i%8;m=n+(int)R(0,20);if(i==19){n=5;m=4;}a=mat(n,m);b=mat(m,1);c=mat(n,1);d=mat(n,n);rnd(a,n*m,-1,1);rnd(b,m,-10,10);
        info=lsq(a,b,n,m,c,d);in_();I("n",n);I("m",m);A("A",a,n*m);A("y",b,m);out_();I("info",info);if(!info){A("x",c,n);A("Q",d,n*n);}end_();free(a);free(b);free(c);free(d);}
    op("filter"); for(i=0;i<24;i++){ static const int nm[][2]={{1,1},{3,2},{6,4},{10,8},{30,20},{60,40}}; n=nm[i%6][0];m=nm[i%6][1];
        a=mat(n,1);b=mat(n,n);c=mat(n,m);d=mat(m,1);e=zeros(m,m);rnd(a,n,-10,10);spd(b,n,i<12?1:100);for(l=0;l<n*m;l++)c[l]=U()<0.5?0:R(-1,1);rnd(d,m,-1,1);
        for(l=0;l<m;l++)for(k=0;k<m;k++)e[l+k*m]=l==k?R(0.01,1)+0.005:0.005;
        if(i%12>=6)for(l=0;l<n;l+=3)if(n>1)a[l]=0; if(i%12==11){b[1+n]=0;}
        in_();I("n",n);I("m",m);A("x",a,n);A("P",b,n*n);A("H",c,n*m);A("v",d,m);A("R",e,m*m);info=filter(a,b,c,d,e,n,m);out_();I("info",info);A("x",a,n);A("P",b,n*n);end_();free(a);free(b);free(c);free(d);free(e);}
    op("smoother"); for(i=0;i<10;i++){n=1+i;a=mat(n,1);b=mat(n,n);c=mat(n,1);d=mat(n,n);e=mat(n,1);f=mat(n,n);rnd(a,n,-10,10);rnd(c,n,-10,10);spd(b,n,1);spd(d,n,2);
        info=smoother(a,b,c,d,n,e,f);in_();I("n",n);A("xf",a,n);A("Qf",b,n*n);A("xb",c,n);A("Qb",d,n*n);out_();I("info",info);A("xs",e,n);A("Qs",f,n*n);end_();free(a);free(b);free(c);free(d);free(e);free(f);}
    op("lambda"); for(i=0;i<40;i++){n=1+i%20;m=2;a=mat(n,1);b=mat(n,n);c=mat(n,m);double s[2]={0};rnd(a,n,-100,100);spd(b,n,i<20?0.01:0.0004*n);
        info=lambda(n,m,a,b,c,s);in_();I("n",n);I("m",m);A("a",a,n);A("Q",b,n*n);out_();I("info",info);if(!info){A("F",c,n*m);A("s",s,m);}end_();free(a);free(b);free(c);}
}
/* ---- 衛星と信号 ---- */
static const int SYS[]={SYS_GPS,SYS_SBS,SYS_GLO,SYS_GAL,SYS_QZS,SYS_CMP,SYS_BD2,SYS_IRN,SYS_NONE,SYS_LEO};
static void sigs(void)
{
    static const char *sid[]={"G00","G33","R00","R28","E37","J11","C00","C64","I15","S19","S59","X01","G","","1","33","64","120","193","G1","g01","120abc","L01"};
    static const char *typ[]={"","BEIDOU-2M","BEIDOU-2I","BEIDOU-2G","BEIDOU-3M","BEIDOU-3I","BLOCK IIF"};
    static const char *opts[]={"","-GL1W","-GL2L -EL7Q","-CL2I","-JL1L","-RL1P"};
    int i,j,k,p,s; char id[32]; prcopt_t o=prcopt_default; snrmask_t mk; int16_t *em;
    op("satno"); for(i=0;i<10;i++)for(p=-1;p<=210;p++){s=satno(SYS[i],p);if(!s&&p>70&&p<119)continue;in_();I("sys",SYS[i]);I("prn",p);out_();I("sat",s);end_();}
    op("satsys"); for(i=-1;i<=MAXSAT+1;i++){p=-1;s=satsys(i,&p);in_();I("sat",i);out_();I("sys",s);I("prn",p);end_();}
    op("satsys_bd2"); for(i=1;i<=MAXSAT;i++)for(j=0;j<7;j++){if(satsys(i,NULL)!=SYS_CMP&&j)continue;p=-1;s=satsys_bd2(i,&p,typ[j]);in_();I("sat",i);S("type",typ[j]);out_();I("sys",s);I("prn",p);end_();}
    op("satno2id"); for(i=-1;i<=MAXSAT+1;i++){id[0]=0;satno2id(i,id);in_();I("sat",i);out_();S("id",id);end_();}
    op("satid2no"); for(i=1;i<=MAXSAT;i++){satno2id(i,id);in_();S("id",id);out_();I("sat",satid2no(id));end_();} for(i=0;i<23;i++){in_();S("id",sid[i]);out_();I("sat",satid2no(sid[i]));end_();}
    op("code2obs"); for(i=0;i<=MAXCODE+2;i++){in_();I("code",i);out_();S("obs",code2obs(i));end_();}
    op("obs2code"); for(i=0;i<=MAXCODE;i++){in_();S("obs",code2obs(i));out_();I("code",obs2code(code2obs(i)));end_();} {static const char*x[]={"0C","1","C","1c","ZZ"};for(i=0;i<5;i++){in_();S("obs",x[i]);out_();I("code",obs2code(x[i]));end_();}}
    op("code2idx"); for(i=0;i<10;i++)for(j=0;j<=MAXCODE;j++){in_();I("sys",SYS[i]);I("code",j);out_();I("idx",code2idx(SYS[i],j));end_();}
    op("code2freq"); for(i=0;i<10;i++)for(j=0;j<=MAXCODE;j++)for(k=-8;k<=7;k++){if(SYS[i]!=SYS_GLO&&k)continue;in_();I("sys",SYS[i]);I("code",j);I("fcn",k);out_();D("freq",code2freq(SYS[i],j,k));end_();}
    op("freq_idx2freq_num"); for(i=0;i<10;i++)for(j=-1;j<=MAXFREQ+1;j++){in_();I("sys",SYS[i]);I("freq_idx",j);out_();I("freq_num",freq_idx2freq_num(SYS[i],j));end_();}
    op("getcodepri"); for(k=0;k<6;k++)for(i=0;i<10;i++)for(j=0;j<=MAXCODE;j++){in_();I("sys",SYS[i]);I("code",j);S("opt",opts[k]);out_();I("pri",getcodepri(SYS[i],j,opts[k]));end_();}
    memset(&mk,0,sizeof mk);mk.ena[0]=1;for(i=0;i<9;i++){mk.mask[0][i]=20+3*i;mk.mask[1][i]=45-2.5*i;}
    op("testsnr"); for(i=0;i<150;i++){int b=i%10==0,f=i%7==0?-1:i%7==1?NFREQ:i%2;double el=i%15==0?0:i%15==1?PI/2:R(0,PI/2),sn=R(15,50);in_();I("base",b);I("idx",f);D("el",el);D("snr",sn);key("ena");fprintf(fp,"[1,0]");A("mask0",mk.mask[0],9);A("mask1",mk.mask[1],9);out_();I("masked",testsnr(b,f,el,sn,&mk));end_();}
    em=calloc(360,sizeof*em);for(i=0;i<360;i++)em[i]=(i*37)%300;
    op("testelmask"); for(i=0;i<100;i++){double az[2]={i<4?i*PI/2-2*PI:R(-2*PI,4*PI),R(-0.1,0.6)};in_();S("elmask","elmask[i]=(i*37)%300 (0.1deg)");A("azel",az,2);out_();I("masked",testelmask(az,em));end_();}
    static const int ns[]={0,0x7F,SYS_GPS,SYS_QZS|SYS_CMP},hv[]={-1,0,1,2,4,8,0x10,0x11,0x1D,0x20,0x3F,82,9,5}; static const double vr[]={0,1,89999,90001};
    op("satexclude"); for(i=0;i<8;i++){static const int sy[]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_QZS,SYS_CMP,SYS_IRN,SYS_SBS,SYS_GPS};s=satno(sy[i],sy[i]==SYS_QZS?194:sy[i]==SYS_SBS?129:3);
        for(j=0;j<14;j++)for(k=0;k<4;k++)for(p=0;p<4;p++){int ex=(j+k+p)%5==0?1:(j+k+p)%5==1?2:0;if(k>1&&p)continue;memset(o.exsats,0,MAXSAT);o.exsats[s-1]=ex;o.navsys=ns[p?p:1];
            in_();I("sat",s);D("var",vr[k]);I("svh",hv[j]);I("exsats",ex);I("navsys",o.navsys);I("opt",p!=0);out_();I("excluded",satexclude(s,vr[k],hv[j],p?&o:NULL));end_();}}
}
/* ---- 補正モデル ---- */
static void models(void)
{
    static const double ion[2][8]={{0.1118E-07,-0.7451E-08,-0.5961E-07,0.1192E-06,0.1167E+06,-0.2294E+06,-0.1311E+06,0.1049E+07},{0}};
    int i; double p[3],az[2],w,m;
    op("tropmodel"); for(i=0;i<60;i++){p[0]=R(-PI/2,PI/2);p[1]=R(-PI,PI);p[2]=i%10==0?-200:i%10==1?2e4:i%10==2?-50:R(0,5000);az[0]=R(0,2*PI);az[1]=i%12==0?0:R(0.02,PI/2);double h=i%3?0.7:0;in_();T("time",ts_[i]);A("pos",p,3);A("azel",az,2);D("humi",h);out_();D("trop",tropmodel(ts_[i],p,az,h));end_();}
    op("tropmapf"); for(i=0;i<60;i++){p[0]=R(-PI/2,PI/2);p[1]=R(-PI,PI);p[2]=i%10==0?-1500:R(0,5000);az[0]=0;az[1]=i%12==0?0:R(0.02,PI/2);w=0;m=tropmapf(ts_[i],p,az,&w);in_();T("time",ts_[i]);A("pos",p,3);A("azel",az,2);out_();D("mapfd",m);D("mapfw",w);end_();}
    op("ionmodel"); for(i=0;i<60;i++){p[0]=R(-PI/2,PI/2);p[1]=R(-PI,PI);p[2]=i%10==0?-1500:R(0,5000);az[0]=R(0,2*PI);az[1]=i%12==0?0:R(0.02,PI/2);const double*q=ion[i%4==3];in_();T("t",ts_[i]);A("ion",q,8);A("pos",p,3);A("azel",az,2);out_();D("ion",ionmodel(ts_[i],q,p,az));end_();}
    op("ionmapf"); for(i=0;i<30;i++){p[0]=p[1]=0;p[2]=R(0,5000);az[0]=0;az[1]=R(0,PI/2);in_();A("pos",p,3);A("azel",az,2);out_();D("mapf",ionmapf(p,az));end_();}
}
/* ---- 解の出力 ---- */
static ssat_t sst[MAXSAT];
static void sols(void)
{
    static uint8_t b[65536]; int i,j,n,c=0; solopt_t o; sol_t s; gtime_t t0;
    static const char *sep[]={""," ",",","\\t",";;"}; static const double rb[3]={-4467103.1933,2683039.4751,-3666948.7458};
    double ep[6]={2026,8,5,0,0,0},pos[3]; t0=epoch2time(ep);
#define SO() key("opt");fprintf(fp,"{\"posf\":%d,\"times\":%d,\"timef\":%d,\"timeu\":%d,\"degf\":%d,\"outvel\":%d,\"height\":%d,\"geoid\":0,\"sep\":\"%s\",\"maxsolstd\":\"%a\"}",o.posf,o.times,o.timef,o.timeu,o.degf,o.outvel,o.height,!strcmp(o.sep,"\\t")?"\\\\t":o.sep,o.maxsolstd)
    op("outsolheads"); for(i=0;i<4;i++)for(j=0;j<5;j++)for(n=0;n<24;n++){o=solopt_default;o.posf=i;strcpy(o.sep,sep[j]);o.times=n%3;o.timef=(n/3)&1;o.degf=(n/6)&1;o.outvel=(n/12)&1;o.timeu=(n+j)%5;o.height=n%4==3;o.outhead=1;if(j>1&&n%5)continue;
        b[outsolheads(b,&o)]=0;in_();SO();out_();S("s",(char*)b);end_();}
#define SOL() T("time",s.time);A("rr",s.rr,6);{double q[6];int z;for(z=0;z<6;z++)q[z]=s.qr[z];A("qr",q,6);for(z=0;z<6;z++)q[z]=s.qv[z];A("qv",q,6);}I("stat",s.stat);I("ns",s.ns);D("age",s.age);D("ratio",s.ratio)
#define MK(i) do{memset(&s,0,sizeof s);s.time=timeadd(t0,(i)%6==0?604800*(i)+259199.99996:(i)%6==1?0:floor(R(0,5e5))+((i)&1?0:R(0,1)));\
      {int z;for(z=0;z<2;z++)pos[z]=PLH[7+(i)%3][z]*D2R*((i)%4==3?-1:1);pos[2]=PLH[7+(i)%3][2];pos2ecef(pos,s.rr);\
      for(z=0;z<3;z++){s.rr[z]+=R(-1,1);s.rr[z+3]=R(-1,1)*((i)%3==0?0.1:30);s.qr[z]=(float)R(0,0.01);s.qr[z+3]=(float)R(-0.003,0.003);s.qv[z]=(float)R(0,0.1);s.qv[z+3]=(float)R(-0.03,0.03);}}\
      s.stat=(i)%8;s.ns=(uint8_t)R(4,45);s.age=(float)((i)%5==0?-1.25:R(0,30));s.ratio=(float)((i)%7==0?1234.56:R(0,99));}while(0)
    op("outsols"); for(i=0;i<4;i++)for(j=0;j<120;j++){o=solopt_default;o.posf=i;strcpy(o.sep,sep[j%5]);o.times=j%3;o.timef=(j/2)&1;o.timeu=j%14-1;o.degf=(j/3)&1;o.outvel=(j/4)&1;o.height=(j/5)&1;o.maxsolstd=j%11==0?0.05:0;MK(j);if(j%8==0)s.stat=1+j%7;if(j%16==8)s.stat=0;
        n=outsols(b,&s,rb,&o);b[n]=0;in_();I("seq",c++);SOL();A("rb",rb,3);SO();out_();S("s",(char*)b);end_();}
    op("outnmea_rmc"); for(j=0;j<40;j++){MK(j);n=outnmea_rmc(b,&s);b[n]=0;in_();I("seq",j);SOL();out_();S("s",(char*)b);end_();}
    op("outnmea_gga"); for(j=0;j<40;j++){MK(j);n=outnmea_gga(b,&s);b[n]=0;in_();SOL();out_();S("s",(char*)b);end_();}
    for(i=0;i<2;i++){op(i?"outnmea_gsv":"outnmea_gsa");for(j=0;j<20;j++){MK(j);memset(sst,0,sizeof sst);in_();SOL();key("ssat");fputc('[',fp);
        int f=1,k;for(k=0;k<MAXSAT;k++){int ds=satsys(k+1,NULL);if(!ds||U()>(j==1?0.8:0.2)||(j==0)||(j==2&&ds!=SYS_GPS))continue;sst[k].sys=ds;sst[k].vs=U()<0.8;sst[k].azel[0]=R(0,2*PI);sst[k].azel[1]=R(-0.05,PI/2);sst[k].snr[0]=(uint16_t)(R(20,55)/SNR_UNIT);
            fprintf(fp,"%s{\"sat\":%d,\"vs\":%d,\"az\":\"%a\",\"el\":\"%a\",\"snr\":\"%a\"}",f?"":",",k+1,sst[k].vs,sst[k].azel[0],sst[k].azel[1],sst[k].snr[0]*SNR_UNIT);f=0;}
        fputc(']',fp);n=i?outnmea_gsv(b,&s,sst):outnmea_gsa(b,&s,sst);b[n]=0;out_();S("s",(char*)b);end_();}}
}
static void bits(void)
{
    uint8_t b[32]; int i,j; op("bits"); for(i=0;i<60;i++){int pos=(int)R(0,200),len=1+(int)R(0,32);char h[65];for(j=0;j<32;j++){b[j]=(uint8_t)R(0,256);sprintf(h+2*j,"%02x",b[j]);}
        in_();S("hex",h);I("pos",pos);I("len",len);out_();I("getbitu",getbitu(b,pos,len));I("getbits",getbits(b,pos,len));I("crc32",rtk_crc32(b,32));I("crc24q",rtk_crc24q(b,32));I("crc16",rtk_crc16(b,32));end_();}
}
int main(int argc,char**argv){ if(argc<2)return 2; dir=argv[1]; mktimes(); times(); coords(); mats(); sigs(); models(); sols(); bits(); fclose(fp); return 0; }
