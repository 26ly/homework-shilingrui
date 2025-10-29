#include<bits/stdc++.h>

using namespace std;

double x,y,angle,tx,ty;
double cosa,sina;

struct node{
    double arr[5][5];
}ju[10];

node operator*(node a,node b){
    node c;
    memset(c.arr,0,sizeof(c.arr));
    for(int i=1;i<=3;i++){
        for(int j=1;j<=3;j++){
            for(int k=1;k<=3;k++){
                c.arr[i][j]+=a.arr[i][k]*b.arr[k][j];
            }
        }
    }
    return c;
}

int main(){
    cin>>x>>y>>angle>>tx>>ty;
    cosa=cos(angle/180*acos(-1));
    sina=sin(angle/180*acos(-1));
  //  cout<<cosa<<" "<<sina<<"\n";
    ju[1].arr[1][1]=x,ju[1].arr[1][2]=y,ju[1].arr[1][3]=1;
    ju[2].arr[1][1]=cosa,ju[2].arr[2][1]=-sina,ju[2].arr[3][1]=tx,ju[2].arr[1][2]=sina,ju[2].arr[2][2]=cosa,ju[2].arr[3][2]=ty,ju[2].arr[1][3]=0,ju[2].arr[2][3]=0,ju[2].arr[3][3]=1;
    ju[3].arr[1][1]=cosa,ju[3].arr[2][1]=-sina,ju[3].arr[3][1]=0,ju[3].arr[1][2]=sina,ju[3].arr[2][2]=cosa,ju[3].arr[3][2]=0,ju[3].arr[1][3]=ju[3].arr[2][3]=1,ju[3].arr[3][3]=1;
    ju[4].arr[1][1]=1,ju[4].arr[2][1]=0,ju[4].arr[3][1]=tx,ju[4].arr[1][2]=0,ju[4].arr[2][2]=1,ju[4].arr[3][2]=ty,ju[4].arr[1][3]=0,ju[4].arr[2][3]=0,ju[4].arr[3][3]=1;
    ju[5]=ju[1]*ju[2];
    printf("%.2lf %.2lf ",ju[5].arr[1][1],ju[5].arr[1][2]);
    ju[5]=ju[1]*ju[4];
    ju[5]=ju[5]*ju[3];
    printf("%.2lf %.2lf",ju[5].arr[1][1],ju[5].arr[1][2]);
    return 0;
}