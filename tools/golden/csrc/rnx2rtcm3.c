/* RINEX -> RTCM3 (1006,1019,1044,1046,MSM7 GPS/GAL/QZS) and read-back check, using MALIB's own encoder/decoder */
#include "rtklib.h"
extern int showmsg(const char *f,...){(void)f;return 0;} extern void settspan(gtime_t a,gtime_t b){} extern void settime(gtime_t t){}
static obs_t O={0}; static nav_t N={0}; static sta_t S={{0}}; static rtcm_t *RR,*DD;
#define R (*RR)
#define D (*DD)
static void put(FILE*f,int type,int sync){ if(gen_rtcm3(&R,type,0,sync)) fwrite(R.buff,R.nbyte,1,f); else printf("encode fail %d\n",type);}
int main(int c,char**v){ /* obs nav out hours */
  RR=calloc(1,sizeof(rtcm_t)); DD=calloc(1,sizeof(rtcm_t)); FILE*f; int i,j,k,s,sys[3]={SYS_GPS,SYS_GAL,SYS_QZS},ty[3]={1077,1097,1117}; gtime_t z={0},te; double ep[6]={2026,8,5,0,0,0};
  te=timeadd(epoch2time(ep),atof(v[4])*3600-1);
  readrnxt(v[1],1,z,te,0.0,"",&O,&N,&S); readrnx(v[2],0,"",NULL,&N,NULL); sortobs(&O); uniqnav(&N);
  init_rtcm(&R); init_rtcm(&D); R.staid=1; matcpy(R.sta.pos,S.pos,3,1); R.sta.hgt=0; f=fopen(v[3],"wb");
  long neph=0,nep=0; static char sent[100000]={0};
  for(i=0;i<O.n;i=j){ gtime_t t=O.data[i].time; for(j=i;j<O.n&&timediff(O.data[j].time,t)<0.01;j++); R.time=t;
    if(nep++%10==0) put(f,1006,0);
    for(k=0;k<N.n&&k<100000;k++){ double dt=timediff(N.eph[k].toe,t); s=satsys(N.eph[k].sat,NULL);
      if(sent[k]||fabs(dt)>7300||!(s==SYS_GPS||s==SYS_GAL||s==SYS_QZS)) continue; if(s==SYS_GAL&&!(N.eph[k].code&(1<<9)))continue;
      sent[k]=1; R.nav.eph[N.eph[k].sat-1]=N.eph[k]; R.ephsat=N.eph[k].sat; R.ephset=0; put(f,s==SYS_GPS?1019:s==SYS_QZS?1044:1046,0); neph++; }
    int last=-1,a; for(s=0;s<3;s++) for(a=i;a<j;a++) if(satsys(O.data[a].sat,NULL)==sys[s]) last=s;
    for(s=0;s<=last;s++){ int id[MAXOBS],n=0; for(a=i;a<j;a++) if(satsys(O.data[a].sat,NULL)==sys[s]) id[n++]=a;
      for(a=0;a<n;a+=8){ R.obs.n=0; for(k=a;k<n&&k<a+8;k++) R.obs.data[R.obs.n++]=O.data[id[k]]; put(f,ty[s],!(s==last&&a+8>=n)); } } }
  fclose(f);
  /* read back */
  f=fopen(v[3],"rb"); int r,p=0; long no=0,ns=0,miss=0,code=0,eph=0; double mp=0,ml=0; D.time=O.data[0].time;
  while((r=input_rtcm3f(&D,f,0))>-2){ if(r==2)eph++; if(r!=1)continue; no++;
    for(i=0;i<D.obs.n;i++){ obsd_t*d=D.obs.data+i; while(p<O.n&&timediff(O.data[p].time,d->time)<-0.01)p++;
      for(k=p;k<O.n&&timediff(O.data[k].time,d->time)<0.01;k++) if(O.data[k].sat==d->sat)break;
      if(k>=O.n||O.data[k].sat!=d->sat){miss++;continue;}
      int q; for(q=0;q<NFREQ+NEXOBS;q++){ obsd_t*o=O.data+k; if(!d->code[q])continue; int w; for(w=0;w<NFREQ+NEXOBS;w++) if(o->code[w]==d->code[q])break;
        if(w==NFREQ+NEXOBS){code++;continue;} ns++; if(d->P[q]&&o->P[w]) mp=fmax(mp,fabs(d->P[q]-o->P[w])); if(d->L[q]&&o->L[w]){double x=d->L[q]-o->L[w]; ml=fmax(ml,fabs(x-floor(x+0.5)));} } } }
  printf("in: %ld epochs %d sat-obs %ld eph | out: %ld epochs %ld signals %ld eph, unmatched sat %ld code %ld, max dP %.4f m, max frac dL %.4f cyc\n",nep,O.n,neph,no,ns,eph,miss,code,mp,ml);
  return 0; }
