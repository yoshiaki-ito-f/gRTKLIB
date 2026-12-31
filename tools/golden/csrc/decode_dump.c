/* 解読の正解データ。RINEX、RTCM3、BINEX、L6E、L6Dを読み、観測、暦、SSR、電離層補正をJSON Linesで標準出力に書く。
 * 使い方: decode_dump rinex|rtcm3|binex|l6 <ファイル> <開始 y/m/d h:m:s> <秒数>
 * 行の並びは、rinexは読み込み後の並び(sortobs、uniqnavの後)、それ以外は解読した順。
 * 実数は%aの文字列、floatで持つ値はdoubleに広げて書く。 */
#include "rtklib.h"
extern int showmsg(const char *f,...){(void)f;return 0;}
extern void settspan(gtime_t a,gtime_t b){(void)a;(void)b;}
extern void settime(gtime_t t){(void)t;}
static char idb[32];
static const char *sid(int sat){idb[0]=0;satno2id(sat,idb);return idb;}
static void T(const char *k,gtime_t t){printf(",\"%s\":[%lld,\"%a\"]",k,(long long)t.time,t.sec);}
static void A(const char *k,const double *v,int n){int i;printf(",\"%s\":[",k);for(i=0;i<n;i++)printf("%s\"%a\"",i?",":"",v[i]);printf("]");}
static void put_obs(const obsd_t *d)
{
    int i,f=1; printf("{\"type\":\"obs\",\"sat\":\"%s\",\"rcv\":%d",sid(d->sat),d->rcv);T("t",d->time);printf(",\"sig\":[");
    for(i=0;i<NFREQ+NEXOBS;i++){ if(!d->code[i]&&d->P[i]==0&&d->L[i]==0)continue;
        printf("%s{\"i\":%d,\"code\":\"%s\",\"P\":\"%a\",\"L\":\"%a\",\"D\":\"%a\",\"snr\":%d,\"lli\":%d}",f?"":",",i,code2obs(d->code[i]),d->P[i],d->L[i],(double)d->D[i],d->SNR[i],d->LLI[i]);f=0;}
    printf("]}\n");
}
static void put_eph(const eph_t *e)
{
    double o[]={e->A,e->e,e->i0,e->OMG0,e->omg,e->M0,e->deln,e->OMGd,e->idot,e->crc,e->crs,e->cuc,e->cus,e->cic,e->cis,e->toes,e->fit,e->f0,e->f1,e->f2,e->Adot,e->ndot};
    printf("{\"type\":\"eph\",\"sat\":\"%s\",\"iode\":%d,\"iodc\":%d,\"sva\":%d,\"svh\":%d,\"week\":%d,\"code\":%d,\"flag\":%d,\"etype\":%d",sid(e->sat),e->iode,e->iodc,e->sva,e->svh,e->week,e->code,e->flag,e->type);
    T("toe",e->toe);T("toc",e->toc);T("ttr",e->ttr);A("orb",o,22);A("tgd",e->tgd,6);printf("}\n");
}
static void put_geph(const geph_t *g)
{
    double c[]={g->taun,g->gamn,g->dtaun}; printf("{\"type\":\"geph\",\"sat\":\"%s\",\"iode\":%d,\"frq\":%d,\"svh\":%d,\"flags\":%d,\"sva\":%d,\"age\":%d",sid(g->sat),g->iode,g->frq,g->svh,g->flags,g->sva,g->age);
    T("toe",g->toe);T("tof",g->tof);A("pos",g->pos,3);A("vel",g->vel,3);A("acc",g->acc,3);A("clk",c,3);printf("}\n");
}
static void put_ssr(int sat,const ssr_t *s)
{
    int i,f=1; printf("{\"type\":\"ssr\",\"sat\":\"%s\",\"t0\":[",sid(sat));for(i=0;i<6;i++)printf("%s[%lld,\"%a\"]",i?",":"",(long long)s->t0[i].time,s->t0[i].sec);printf("]");
    A("udi",s->udi,6);printf(",\"iod\":[%d,%d,%d,%d,%d,%d],\"iode\":%d,\"iodcrc\":%d,\"ura\":%d,\"refd\":%d,\"vendor\":%d",s->iod[0],s->iod[1],s->iod[2],s->iod[3],s->iod[4],s->iod[5],s->iode,s->iodcrc,s->ura,s->refd,s->vendor);
    A("deph",s->deph,3);A("ddeph",s->ddeph,3);A("dclk",s->dclk,3);A("hrclk",&s->hrclk,1);printf(",\"bias\":[");
    for(i=0;i<MAXCODE;i++){if(!s->vcbias[i]&&!s->vpbias[i])continue;printf("%s{\"code\":\"%s\",\"vc\":%d,\"vp\":%d,\"cb\":\"%a\",\"pb\":\"%a\",\"std\":\"%a\",\"disc\":%d}",f?"":",",code2obs(i+1),s->vcbias[i],s->vpbias[i],(double)s->cbias[i],s->pbias[i],(double)s->stdpb[i],s->disc[i]);f=0;}
    printf("]}\n");
}
static void put_iono(int rid,const miono_region_t *r)
{
    int i,j; printf("{\"type\":\"region\",\"rid\":%d,\"alert\":%d,\"narea\":%d}\n",rid,r->ralert,r->narea);
    for(i=0;i<MIONO_MAX_ANUM;i++){const miono_area_t *a=r->area+i;if(!a->avalid)continue;
        printf("{\"type\":\"area\",\"rid\":%d,\"area\":%d,\"sid\":%d,\"stec\":%d",rid,i,a->sid,a->type);A("ref",a->ref,2);A("span",a->span,2);printf("}\n");
        for(j=0;j<MAXSAT;j++){if(!a->sat[j].t0.time)continue;printf("{\"type\":\"stec\",\"rid\":%d,\"area\":%d,\"sat\":\"%s\",\"sqi\":%d",rid,i,sid(j+1),a->sat[j].sqi);T("t0",a->sat[j].t0);A("coef",a->sat[j].coef,6);printf("}\n");}}
}
static void put_sta(const sta_t *s){printf("{\"type\":\"sta\",\"deltype\":%d",s->deltype);A("pos",s->pos,3);A("del",s->del,3);A("hgt",&s->hgt,1);printf("}\n");}

int main(int c,char **v)
{
    double ep[6]={0}; gtime_t t0,te; int r,i,idle=0; FILE *fp; const char *m;
    static nav_t nav; static obs_t obs; static sta_t sta;
    if(c<6)return 2;
    m=v[1]; sscanf(v[3],"%lf/%lf/%lf",ep,ep+1,ep+2); sscanf(v[4],"%lf:%lf:%lf",ep+3,ep+4,ep+5); t0=epoch2time(ep); te=timeadd(t0,atof(v[5]));
    if(!strcmp(m,"rinex")){
        if(readrnxt(v[2],1,t0,timeadd(te,-1e-3),0.0,"",&obs,&nav,&sta)<0)return 1;
        if(obs.n){put_sta(&sta);sortobs(&obs);for(i=0;i<obs.n;i++)put_obs(obs.data+i);}
        if(nav.n||nav.ng){uniqnav(&nav);for(i=0;i<nav.n;i++)put_eph(nav.eph+i);for(i=0;i<nav.ng;i++)put_geph(nav.geph+i);
            printf("{\"type\":\"ion\"");A("gps",nav.ion_gps,8);A("gal",nav.ion_gal,4);A("qzs",nav.ion_qzs,8);A("cmp",nav.ion_cmp,8);A("utc_gps",nav.utc_gps,8);printf("}\n");}
        return 0;
    }
    if(!(fp=fopen(v[2],"rb"))){perror(v[2]);return 1;}
    if(!strcmp(m,"binex")){
        raw_t *w=calloc(1,sizeof*w); if(!init_raw(w,STRFMT_BINEX))return 1; w->time=t0;
        while((r=input_bnxf(w,fp))>-2){ if(timediff(w->time,te)>=0)break;
            if(r==1){sortobs(&w->obs);for(i=0;i<w->obs.n;i++)put_obs(w->obs.data+i);}
            else if(r==2){int p,s=satsys(w->ephsat,&p); if(s==SYS_GLO)put_geph(w->nav.geph+p-1);else put_eph(w->nav.eph+w->ephsat-1+MAXSAT*w->ephset);}
            else if(r==5)put_sta(&w->sta);
            else if(r)printf("{\"type\":\"ret\",\"ret\":%d}\n",r);}
        return 0;
    }
    {   rtcm_t *q=calloc(1,sizeof*q); int l6=!strcmp(m,"l6"); if(!init_rtcm(q))return 1; q->time=t0; if(!q->l6info&&!init_l6info(q))return 1;
        if(l6){for(i=0;i<NSTRIN;i++)init_mcssr(t0,i);init_miono(t0);}
        while((r=l6?input_qzssl6f(q,fp,0):input_rtcm3f(q,fp,0))>-2){ if(timediff(q->time,te)>=0)break;
            if(r==1)for(i=0;i<q->obs.n;i++)put_obs(q->obs.data+i);
            else if(r==2){int p,s=satsys(q->ephsat,&p); if(s==SYS_GLO)put_geph(q->nav.geph+p-1);else put_eph(q->nav.eph+q->ephsat-1+MAXSAT*q->ephset);}
            else if(r==5)put_sta(&q->sta);
            else if(r==10){
                if(l6&&q->l6info->type==QZSS_L6TYPE_MIONO){if(q->l6info->re.rvalid){put_iono(q->l6info->rid,&q->l6info->re);q->l6info->re.rvalid=0;for(i=0;i<MIONO_MAX_ANUM;i++){int j;q->l6info->re.area[i].avalid=0;for(j=0;j<MAXSAT;j++)q->l6info->re.area[i].sat[j].t0.time=0;}}}
                else for(i=0;i<MAXSAT;i++)if(q->ssr[i].update){put_ssr(i+1,q->ssr+i);q->ssr[i].update=0;}
            }
            else if(r)printf("{\"type\":\"ret\",\"ret\":%d}\n",r);
        }
    }
    (void)idle; return 0;
}
