#include<bits/stdc++.h>

using namespace std;

int n;
double arr[55][105];

int main(){
    cin.tie(0);
    cin>>n;
    for(int i=1;i<=n;i++){
        for(int j=1;j<=n;j++){
            cin>>arr[i][j];
        }
    }
    for(int i=1;i<=n;i++){
        arr[i][i+n]=1;
    }
    double maxx;
    int now;
    for(int i=1;i<=n;i++){
        maxx=0;
        now=i;
        for(int j=i;j<=n;j++){
            if(abs(arr[j][i])>maxx){
                maxx=abs(arr[j][i]);
                now=j;
            }
        }
        if(maxx==0){
            cout<<"SINGULAR";
            return 0;
        }
        swap(arr[now],arr[i]);
        for(int j=2*n;j>=i;j--){
            arr[i][j]=arr[i][j]/arr[i][i];
        }
        for(int j=n;j>i;j--){
            for(int k=2*n;k>=i;k--){
                arr[j][k]=arr[j][k]-arr[i][k]*arr[j][i]/arr[i][i];
            }
        }
    }
    for(int i=n;i>=1;i--){
        for(int j=i-1;j>=1;j--){
            double t=arr[j][i]/arr[i][i];
            for(int k=2*n;k>=1;k--){
                arr[j][k]=arr[j][k]-arr[i][k]*t;
            }
        }
    }
    for(int i=1;i<=n;i++){
        for(int j=n+1;j<=2*n;j++){
            printf("%.2lf ",arr[i][j]);
        }
        cout<<"\n";
    }
    return 0;
}