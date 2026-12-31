import re,sys
d=sys.argv[1]
p=d+'/src/rtkcmn.c'; s=open(p,encoding='latin-1').read()
rec='''
/* --- recorder --- */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static FILE *rfp; static const double *rP[8],*rX[8]; int rec_nx=0;
static void w32(int v){fwrite(&v,4,1,rfp);} static void w64(double v){fwrite(&v,8,1,rfp);}
extern int rec_on(void){static int st=0; if(!st){const char*f=getenv("KFREC"); st=1; if(f) rfp=fopen(f,"wb");} return rfp!=NULL;}
extern void rec_reg(int id,const double *x,const double *P,int nx){rX[id]=x;rP[id]=P;rec_nx=nx;}
static int fp(const double*P){int i;if(!P)return -1;for(i=0;i<8;i++)if(rP[i]==P)return i;return -1;}
static int fx(const double*x){int i;if(!x)return -1;for(i=0;i<8;i++)if(rX[i]==x)return i;return -1;}
extern void rec_init(const double*P,int i,double x,double v){int k=fp(P);if(!rec_on()||k<0)return;w32(1);w32(k);w32(i);w64(x);w64(v);}
extern void rec_add(const double*P,int i,double v){int k=fp(P);if(!rec_on()||k<0)return;w32(2);w32(k);w32(i);w64(v);}
extern void rec_set(const double*x,int i,double v){int k=fx(x);if(!rec_on()||k<0)return;w32(3);w32(k);w32(i);w64(v);}
extern void rec_cpy(const double*D,const double*S){int a=fp(D),b=fp(S);if(!rec_on()||a<0||b<0)return;w32(4);w32(a);w32(b);}
extern void rec_filter(const double*P,const double*H,const double*v,const double*R,int n,int m){
 int k=fp(P),i,j,c;if(!rec_on()||k<0)return;w32(5);w32(k);w32(m);
 for(j=0;j<m;j++){for(i=c=0;i<n;i++)if(H[i+j*n]!=0.0)c++;w32(c);for(i=0;i<n;i++)if(H[i+j*n]!=0.0){w32(i);w64(H[i+j*n]);}}
 for(j=0;j<m;j++)w64(v[j]);for(j=0;j<m;j++)w64(R[j+j*m]);}
extern void rec_end(const double*x,const double*P,int n){int i,j,c=0;unsigned long h=1469598103934665603UL,u;
 if(!rec_on())return;w32(6);w32(n);for(i=0;i<n;i++)if(x[i]!=0.0&&P[i+i*n]>0.0)c++;w32(c);
 for(j=0;j<n;j++){if(!(x[j]!=0.0&&P[j+j*n]>0.0))continue;w32(j);w64(x[j]);
  for(i=0;i<n;i++)if(x[i]!=0.0&&P[i+i*n]>0.0){double q=P[i+j*n]+0.0;memcpy(&u,&q,8);h=(h^u)*1099511628211UL;}}
 fwrite(&h,8,1,rfp);}
'''
i=s.index('static int filter_('); i=s.rindex('/* kalman filter',0,i)
j=s.index('extern void matcpy('); j=s.rindex('/* copy matrix',0,j)
s=s[:j]+rec+s[j:]
s=re.sub(r'(extern void matcpy\([^{]*\{\n)',r'\1    if(n==rec_nx&&m==n)rec_cpy(A,B);\n',s)
s=s.replace("    ix=imat(n,1); for (i=k=0;i<n;i++) if (x[i]!=0.0&&P[i+i*n]>0.0) ix[k++]=i;","    rec_filter(P,H,v,R,n,m);\n    ix=imat(n,1); for (i=k=0;i<n;i++) if (x[i]!=0.0&&P[i+i*n]>0.0) ix[k++]=i;")
open(p,'w',encoding='latin-1').write(s)
p=d+'/src/ppp.c'; s=open(p,encoding='latin-1').read()
decl='''extern void rec_reg(int,const double*,const double*,int);extern void rec_init(const double*,int,double,double);
extern void rec_add(const double*,int,double);extern void rec_set(const double*,int,double);extern void rec_end(const double*,const double*,int);
#define ADDP(PP,i,v) do{double _v=(v);rec_add(PP,i,_v);(PP)[(i)*(1+rtk->nx)]+=_v;}while(0)
'''
s=s.replace('static double STD(rtk_t',decl+'static double STD(rtk_t',1)
s=s.replace("    int j;\n    x[i]=xi;\n","    int j;\n    rec_init(P,i,xi,var);\n    x[i]=xi;\n")
n0=s.count('rec_')
subs=[("rtk->P[i*(1+rtk->nx)]+=SQR(rtk->opt.prn[5])*fabs(rtk->tt);","ADDP(rtk->P,i,SQR(rtk->opt.prn[5])*fabs(rtk->tt));"),
("rtk->P[i+i*rtk->nx]+=SQR(rtk->opt.prn[2])*fabs(rtk->tt);","ADDP(rtk->P,i,SQR(rtk->opt.prn[2])*fabs(rtk->tt));"),
("rtk->P[j+j*rtk->nx]+=SQR(rtk->opt.prn[2]*0.1)*fabs(rtk->tt);","ADDP(rtk->P,j,SQR(rtk->opt.prn[2]*0.1)*fabs(rtk->tt));"),
("Pp[j+j*rtk->nx]+=SQR(rtk->opt.prn[1]/sinel)*fabs(rtk->tt);","ADDP(Pp,j,SQR(rtk->opt.prn[1]/sinel)*fabs(rtk->tt));"),
("Pp[j+j*rtk->nx]+=SQR(rtk->opt.prn[6])*fabs(rtk->tt);","ADDP(Pp,j,SQR(rtk->opt.prn[6])*fabs(rtk->tt));"),
("Pp[j+j*rtk->nx]+=SQR(rtk->opt.prn[0])*fabs(rtk->tt);","ADDP(Pp,j,SQR(rtk->opt.prn[0])*fabs(rtk->tt));"),
("            xp[j]=0.0;\n","            xp[j]=0.0; rec_set(xp,j,0.0);\n"),
("if (xp[j]!=0.0) xp[j]+=offset/k;","if (xp[j]!=0.0) {xp[j]+=offset/k; rec_set(xp,j,xp[j]);}"),
("    matcpy(mxp,rtk->x,rtk->nx,1);\n    matcpy(mPp","    rec_reg(1,mxp,mPp,rtk->nx);rec_reg(2,xp,Pp,rtk->nx);rec_reg(3,rtk->xa,rtk->Pa,rtk->nx);\n    matcpy(mxp,rtk->x,rtk->nx,1);\n    matcpy(mPp"),
("    free(mxp); free(mPp);","    rec_end(rtk->x,rtk->P,rtk->nx);\n    free(mxp); free(mPp);"),
("    udstate_ppp(rtk,obs,n,nav,dr);\n","    rec_reg(0,rtk->x,rtk->P,rtk->nx);\n    udstate_ppp(rtk,obs,n,nav,dr);\n")]
for a,b in subs:
    c=s.count(a); print(c,a[:60].strip()); assert c>=1; s=s.replace(a,b)
open(p,'w',encoding='latin-1').write(s)
p=d+'/src/ppp_ar.c'; s=open(p,encoding='latin-1').read()
a="    Pp=mat(rtk->nx,rtk->nx);\n    xp=mat(rtk->nx,1);\n"; assert s.count(a)==1
s=s.replace(a,a+"    rec_reg(4,xp,Pp,rtk->nx);\n").replace("static double q_gamma(","extern void rec_reg(int,const double*,const double*,int);\nstatic double q_gamma(",1)
open(p,'w',encoding='latin-1').write(s)
