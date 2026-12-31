#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
extern int filter(double*,double*,const double*,const double*,const double*,int,int);
extern void matcpy(double*,const double*,int,int);
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1e3+t.tv_nsec*1e-6;}
static char*b;static long p,sz;
static int i32(){int v;memcpy(&v,b+p,4);p+=4;return v;} static double f64(){double v;memcpy(&v,b+p,8);p+=8;return v;}
static void initxp(double *x, double *P, int nx, double xi, double var, int i){int j;x[i]=xi;for(j=0;j<nx;j++){P[i+j*nx]=P[j+i*nx]=i==j?var:0.0;}}
int main(int c,char**a){int nx=atoi(a[2]),k,i,j,m,cnt,bad=0,ep=0;double*x[8],*P[8],ts=0,tc=0,tf=0,t0,t1;
 FILE*f=fopen(a[1],"rb");fseek(f,0,2);sz=ftell(f);rewind(f);b=malloc(sz);if(fread(b,1,sz,f)!=sz)return 1;
 for(i=0;i<8;i++){x[i]=calloc(nx,8);P[i]=calloc((long)nx*nx,8);}
 t0=now();
 while(p<sz){k=i32();
  if(k==1){k=i32();i=i32();double q=f64(),v=f64();initxp(x[k],P[k],nx,q,v,i);}
  else if(k==2){k=i32();i=i32();P[k][(long)i*(1+nx)]+=f64();}
  else if(k==3){k=i32();i=i32();x[k][i]=f64();}
  else if(k==4){t1=now();ts+=t1-t0;k=i32();i=i32();matcpy(x[k],x[i],nx,1);matcpy(P[k],P[i],nx,nx);t0=now();tc+=t0-t1;}
  else if(k==5){t1=now();ts+=t1-t0;k=i32();m=i32();double*H=malloc(8L*nx*m),*v=malloc(8L*m),*R=malloc(8L*m*m);
   for(j=0;j<m;j++){cnt=i32();for(i=0;i<nx;i++)H[i+j*nx]=0.0;while(cnt--){i=i32();H[i+j*nx]=f64();}}
   for(j=0;j<m;j++)v[j]=f64();for(i=0;i<m*m;i++)R[i]=0;for(j=0;j<m;j++)R[j+j*m]=f64();
   if(filter(x[k],P[k],H,v,R,nx,m))printf("err\n");free(H);free(v);free(R);t0=now();tf+=t0-t1;}
  else if(k==6){t1=now();ts+=t1-t0;i32();cnt=i32();while(cnt--){i=i32();if(x[0][i]!=f64())bad++;}p+=8;ep++;t0=now();}
  else return 2;}
 printf("C : epochs=%d bad=%d\nC : ms/epoch total=%.3f state=%.3f copy=%.3f filter=%.3f\n",ep,bad,(ts+tc+tf)/ep,ts/ep,tc/ep,tf/ep);return 0;}
