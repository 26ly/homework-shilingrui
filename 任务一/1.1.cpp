#include<bits/stdc++.h>

using namespace std;

char t;
int a[1005][1005];
int b[1005][1005];
int c[1005][1005];
int r1,c1,r2,c2;

int main(){
    cin.tie(0);
    cout.tie(0);
    t=getchar();
    cin>>r1>>c1;
    for(int i=1;i<=r1;i++){
        for(int j=1;j<=c1;j++){
            cin>>a[i][j];
        }
    }
    cin>>r2>>c2;
    for(int i=1;i<=r2;i++){
        for(int j=1;j<=c2;j++){
            cin>>b[i][j];
        }
    }
    if(t=='+'){
        if(r1!=r2||c1!=c2){
            cout<<"BAD INPUT!"<<endl;
            return 0;
        }
        for(int i=1;i<=r1;i++){
            for(int j=1;j<=c1;j++){
                cout<<a[i][j]+b[i][j]<<" ";
            }
            cout<<" ";
        }
    }else{
        if(c1!=r2){
            cout<<"BAD INPUT!"<<endl;
            return 0;
        }
        for(int i=1;i<=r1;i++){
            for(int j=1;j<=c2;j++){
                int sum=0;
                for(int k=1;k<=c1;k++){
                    sum+=a[i][k]*b[k][j];
                }
                c[i][j]=sum;
            }
        }
        for(int i=1;i<=r1;i++){
            for(int j=1;j<=c2;j++){
                cout<<c[i][j]<<" ";
            }
            cout<<" ";
        }
    }
    return 0;
}