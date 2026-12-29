#include <stdio.h>
#include "GimbalGuard.h"
int main(void){
 float q[3],d[3]; int expected,n=0,fail=0;
 while(scanf("%f%f%f%f%f%f%d",q,q+1,q+2,d,d+1,d+2,&expected)==7){
    ++n;
    if(Guard_Allows(q,d)!=expected)++fail;
 }
 printf("%d samples, %d mismatches\n",n,fail);
 return fail || !n;
}
