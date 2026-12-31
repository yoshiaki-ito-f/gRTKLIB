/* MALIBの設定表(sysopts, rcvopts)を実物から書き出し、不正値の挙動を実際に試す。
 * rtkrcv.cを取り込むため、mainの名前だけを変える。MALIBのソースは変更しない。
 * 出力はタブ区切り。値の中のタブと改行は現れない。 */
#define main rtkrcv_main
#include "rtkrcv.c"
#undef main

static int str2enum_probe(const char *v, const char *comment, int *got)
{
    opt_t o={"probe",3,NULL,NULL}; o.var=got; o.comment=comment; *got=-999;
    return str2opt(&o,v);
}
static void val(const opt_t *o, char *s)
{
    s[0]='\0';
    if (o->format!=4) opt2str(o,s);
}
static void probe(opt_t *o, const char *in, const char *tag)
{
    char before[2048],after[2048],save[2048];
    int st;
    if (o->format==2) return;               /* 文字列は常に受理 */
    val(o,before); strcpy(save,before);
    st=str2opt(o,in);
    val(o,after);
    printf("P\t%s\t%s\t%s\t%d\t%s\t%s\n",o->name,tag,in,st,before,after);
    if (o->format==0) *(int *)o->var=atoi(save);
    if (o->format==1) *(double *)o->var=atof(save);
    if (o->format==3) { char b[2050]; if (!str2opt(o,save)) { sprintf(b,"%s",save); *(int *)o->var=atoi(b);} }
}
static void table(const char *name, opt_t *t)
{
    static const char *in[][2]={{"empty",""},{"garbage","zzz"},{"trailing","1abc"},
        {"leading_space"," 1"},{"negative","-1"},{"huge","99999"},{"nan","nan"},{NULL,NULL}};
    char s[2048]; int i,j;
    for (i=0;*t[i].name;i++) {
        val(t+i,s);
        printf("O\t%s\t%d\t%s\t%d\t%s\t%s\n",name,i,t[i].name,t[i].format,t[i].comment,s);
    }
    for (i=0;*t[i].name;i++) for (j=0;in[j][0];j++) probe(t+i,in[j][1],in[j][0]);
    /* 名前の部分一致: 自分の名前で引いて別の項目に当たるもの */
    for (i=0;*t[i].name;i++) {
        opt_t *o=searchopt(t[i].name,t);
        if (o!=t+i) printf("S\t%s\t%s\n",t[i].name,o->name);
    }
    /* 列挙名と番号を1つずつ入力し、別の番号になるもの */
    for (i=0;*t[i].name;i++) if (t[i].format==3) {
        char c[1024],*p; strcpy(c,t[i].comment);
        for (p=strtok(c,",");p;p=strtok(NULL,",")) {
            int want=atoi(p),got,k; char *q=strchr(p,':')+1,num[16];
            sprintf(num,"%d",want);
            for (k=0;k<2;k++) {
                /* strtokの途中なので、入力値は複製して使う */
                char v[64]; int st; strcpy(v,k?num:q);
                st=str2enum_probe(v,t[i].comment,&got);
                if (!st||got!=want) printf("E\t%s\t%s\t%d\t%d\t%d\n",t[i].name,v,want,st,got);
            }
        }
    }
}
int main(void)
{
    resetsysopts(); getsysopts(&prcopt,solopt,&filopt);
    table("rcvopts",rcvopts); table("sysopts",sysopts);
    return 0;
}
