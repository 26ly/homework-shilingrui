// 题目3.2-voronoi planner
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <bits/stdc++.h>

using namespace std;

rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;

struct pathpoint{
    double x,y,z;
    double ox,oy,oz,ow;
    string frame_id;
};
vector<pathpoint> pathdata;
bool m1=0,m2=0,m3=0;

double mapr = 0.0;
double mapx = 0.0;
double mapy = 0.0;
int bx = 0.0;
int by = 0.0;  
int w = 0;
int h = 0;

int arr[1005][1005];
int pre[1005][1005];
int ex = 0.0;
int ey = 0.0;

double sx,sy;
double gx,gy;

// Voronoi相关变量
bool vmap[1005][1005];  // Voronoi骨架
double dmap[1005][1005]; // 距离场

pair<int, int> wtg(double world_x, double world_y) {
    int grid_x = static_cast<int>((world_x - mapx) / mapr);
    int grid_y = static_cast<int>((world_y - mapy) / mapr);
    return {grid_x, grid_y};
}

pair<double, double> gtw(int grid_x, int grid_y) {
    double world_x = mapx + (grid_x + 0.5) * mapr;
    double world_y = mapy + (grid_y + 0.5) * mapr;
    return {world_x, world_y};
}

void add(double x, double y, double z = 0.0, double ox = 0.0, double oy = 0.0, double oz = 0.0, double ow = 1.0) {
    pathpoint point;
    point.x = x;
    point.y = y; 
    point.z = z;
    point.ox = ox;
    point.oy = oy;
    point.oz = oz;
    point.ow = ow;
    point.frame_id = "map";
    pathdata.push_back(point);
}

void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    sx = msg->pose.pose.position.x;
    sy = msg->pose.pose.position.y;
    m3=true;
}

void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    w = static_cast<int>(msg->info.width);
    h = static_cast<int>(msg->info.height);
    mapr = msg->info.resolution;
    mapx = msg->info.origin.position.x;
    mapy = msg->info.origin.position.y;
    for (int yy = 0; yy < h; yy++) {
        for (int xx = 0; xx < w; xx++) {
            int index = yy * w + xx;  
            arr[xx][yy] = static_cast<int>(msg->data[index]);
        }
    }
    m2=true;
}

void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    gx = msg->pose.position.x;
    gy = msg->pose.position.y;
    m1=true;
}

struct dij{
    int x,y;
    int cost;
};

bool operator <(dij a,dij b){
    return a.cost>b.cost;
}

priority_queue<dij> bf;
int dis[1005][1005];
int xx,yy;
int nowx,nowy;
int dx[4]={0,0,-1,1};
int dy[4]={1,-1,0,0};
bool vis[1005][1005];
stack<int> path;

// 计算距离场
void calcd(){
    for(int i=0;i<w;i++){
        for(int j=0;j<h;j++){
            if(arr[i][j]!=0){
                dmap[i][j]=0;
            }else{
                dmap[i][j]=10000;
            }
        }
    }
    
    for(int i=0;i<w;i++){
        for(int j=0;j<h;j++){
            if(arr[i][j]!=0) continue;
            if(i>0) dmap[i][j]=min(dmap[i][j],dmap[i-1][j]+1);
            if(j>0) dmap[i][j]=min(dmap[i][j],dmap[i][j-1]+1);
        }
    }
    
    for(int i=w-1;i>=0;i--){
        for(int j=h-1;j>=0;j--){
            if(arr[i][j]!=0) continue;
            if(i<w-1) dmap[i][j]=min(dmap[i][j],dmap[i+1][j]+1);
            if(j<h-1) dmap[i][j]=min(dmap[i][j],dmap[i][j+1]+1);
        }
    }
}

// 找Voronoi骨架
void findv(){
    for(int i=1;i<w-1;i++){
        for(int j=1;j<h-1;j++){
            if(arr[i][j]!=0){
                vmap[i][j]=0;
                continue;
            }
            
            double nowd=dmap[i][j];
            bool ok=1;
            
            for(int k=0;k<4;k++){
                int ni=i+dx[k],nj=j+dy[k];
                if(dmap[ni][nj]>nowd){
                    ok=0;
                    break;
                }
            }
            vmap[i][j]=ok;
        }
    }
}

// 找最近的Voronoi点
pair<int,int> findvp(int x,int y){
    queue<pair<int,int>> q;
    bool vv[1005][1005]={0};
    
    q.push({x,y});
    vv[x][y]=1;
    
    while(!q.empty()){
        auto t=q.front();
        q.pop();
        int tx=t.first,ty=t.second;
        
        if(vmap[tx][ty]){
            return {tx,ty};
        }
        
        for(int i=0;i<4;i++){
            int nx=tx+dx[i],ny=ty+dy[i];
            if(nx>=0&&nx<w&&ny>=0&&ny<h&&!vv[nx][ny]&&arr[nx][ny]==0){
                vv[nx][ny]=1;
                q.push({nx,ny});
            }
        }
    }
    
    return {x,y};
}

// 普通A*
void bfs1(int sx,int sy,int ex,int ey){
    dis[sx][sy]=0;
    //cout<<sx<<" "<<sy<<" "<<ex<<" "<<ey<<"\n";
    bf.push(dij{sx,sy,abs(ex-sx)+abs(ey-sy)});
    while(!bf.empty()){
        dij t=bf.top();
        bf.pop();
        nowx=t.x,nowy=t.y;
        //cout<<nowx<<" "<<nowy<<'\n';
        if(vis[nowx][nowy]){
            continue;
        }
        vis[nowx][nowy]=1;
        if(nowx==ex&&nowy==ey){
            break;
        }
        for(int i=0;i<4;i++){
            xx=nowx+dx[i];
            yy=nowy+dy[i];
            if(xx<0||yy<0||xx>=w||yy>=h||arr[xx][yy]!=0){
                continue;
            }
            if(dis[xx][yy]>dis[nowx][nowy]+1){
                dis[xx][yy]=dis[nowx][nowy]+1;
                int nowcost=dis[xx][yy]+abs(xx-ex)+abs(yy-ey);
                pre[xx][yy]=i;
                bf.push(dij{xx,yy,nowcost});
            }
        }
    }
}

// Voronoi A*
bool bfs2vis;
void bfs2(int sx,int sy,int ex,int ey){
    //cout<<sx<<" "<<sy<<" "<<ex<<' '<<ey<<'\n';
    dis[sx][sy]=0;
    bf.push(dij{sx,sy,abs(ex-sx)+abs(ey-sy)});
    while(!bf.empty()){
        dij t=bf.top();
        bf.pop();
        nowx=t.x,nowy=t.y;
        //cout<<nowx<<" "<<nowy<<" "<<vis[nowx][nowy]<<"\n";
        if(vis[nowx][nowy]){
            continue;
        }
        vis[nowx][nowy]=1;
        if(nowx==ex&&nowy==ey){
            bfs2vis=1;
            break;
        }
        for(int i=0;i<4;i++){
            xx=nowx+dx[i];
            yy=nowy+dy[i];
            if(xx<0||yy<0||xx>=w||yy>=h||arr[xx][yy]!=0){
                continue;
            }
            if(!vmap[xx][yy]){
                continue;
            }
            if(dis[xx][yy]>dis[nowx][nowy]+1){
                dis[xx][yy]=dis[nowx][nowy]+1;
                int nowcost=dis[xx][yy]+abs(xx-ex)+abs(yy-ey);
                pre[xx][yy]=i;
                bf.push(dij{xx,yy,nowcost});
            }
        }
    }
}

void publishpath(){
    auto path_msg = std::make_shared<nav_msgs::msg::Path>();
    path_msg->header.stamp = rclcpp::Clock().now();
    path_msg->header.frame_id = "map";
    for (const auto& point : pathdata) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.stamp = path_msg->header.stamp;
        pose_stamped.header.frame_id = point.frame_id;
        pose_stamped.pose.position.x = point.x;
        pose_stamped.pose.position.y = point.y;
        pose_stamped.pose.position.z = point.z;
        pose_stamped.pose.orientation.x = point.ox;
        pose_stamped.pose.orientation.y = point.oy;
        pose_stamped.pose.orientation.z = point.oz;
        pose_stamped.pose.orientation.w = point.ow;
        path_msg->poses.push_back(pose_stamped);
    }
    path_pub->publish(*path_msg);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("voronoi_node");
    
    auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, odomCallback);
    auto map_sub = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10, mapCallback);
    auto goal_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal", 10, goalCallback);
        
    while ((!m1||!m2||!m3)&&rclcpp::ok()) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    auto sg = wtg(sx, sy);
    auto gg = wtg(gx, gy);
    
    bx = sg.first;
    by= sg.second;
    ex = gg.first;
    ey = gg.second;
    
    memset(dis,0x3F,sizeof(dis));
    memset(vis,0,sizeof(vis));
    
    // Voronoi处理
    calcd();
    findv();
    
    // 找Voronoi点
    auto sv = findvp(bx,by);
    auto gv = findvp(ex,ey);
    stack<int> p1,p2,p3;
    //cout<<1<<"\n";
    // 1. 起点到起点Voronoi
    memset(dis,0x3F,sizeof(dis));
    memset(vis,0,sizeof(vis));
    while(!bf.empty()){
        bf.pop();
    }
    bfs1(bx,by,sv.first,sv.second);
    nowx=sv.first,nowy=sv.second;
    while(nowx!=bx||nowy!=by){
        p1.push(pre[nowx][nowy]);
        xx=nowx,yy=nowy;
        nowx-=dx[pre[xx][yy]];
        nowy-=dy[pre[xx][yy]];
        cout<<nowx<<" "<<nowy<<'\n';
    }
    
    // 2. Voronoi路径
    memset(dis,0x3F,sizeof(dis));
    memset(vis,0,sizeof(vis));
    while(!bf.empty()){
        bf.pop();
    }
    bfs2(sv.first,sv.second,gv.first,gv.second);
    nowx=gv.first,nowy=gv.second;
    if(bfs2vis==1){
        while(nowx!=sv.first||nowy!=sv.second){
            p2.push(pre[nowx][nowy]);
            xx=nowx,yy=nowy;
            nowx-=dx[pre[xx][yy]];
            nowy-=dy[pre[xx][yy]];
        }
    }else{
        memset(dis,0x3F,sizeof(dis));
        memset(vis,0,sizeof(vis));
        while(!bf.empty()){
            bf.pop();
        }
        bfs1(sv.first,sv.second,gv.first,gv.second);
        nowx=gv.first,nowy=gv.second;
        while(nowx!=sv.first||nowy!=sv.second){
            p2.push(pre[nowx][nowy]);
            xx=nowx,yy=nowy;
            nowx-=dx[pre[xx][yy]];
            nowy-=dy[pre[xx][yy]];
        }
    }
    
    //cout<<2<<"\n";
    // 3. 终点Voronoi到终点
    memset(dis,0x3F,sizeof(dis));
    memset(vis,0,sizeof(vis));
    while(!bf.empty()){
        bf.pop();
    }    
    bfs1(gv.first,gv.second,ex,ey);
    //cout<<3<<'\n';
    nowx=ex,nowy=ey;
    while(nowx!=gv.first||nowy!=gv.second){
        p3.push(pre[nowx][nowy]);
        xx=nowx,yy=nowy;
        nowx-=dx[pre[xx][yy]];
        nowy-=dy[pre[xx][yy]];
    }
    
    path_pub=node->create_publisher<nav_msgs::msg::Path>("/path",10);
    
    // 生成完整路径
    nowx=bx,nowy=by;
    int tmp;
    
    // 第一段
    while(!p1.empty()){
        tmp=p1.top();
        p1.pop();
        auto wp=gtw(nowx,nowy);
        add(wp.first,wp.second);
        nowx+=dx[tmp];
        nowy+=dy[tmp];
    }
    
    // 第二段
    while(!p2.empty()){
        tmp=p2.top();
        p2.pop();
        auto wp=gtw(nowx,nowy);
        add(wp.first,wp.second);
        nowx+=dx[tmp];
        nowy+=dy[tmp];
    }
    
    // 第三段
    while(!p3.empty()){
        tmp=p3.top();
        p3.pop();
        auto wp=gtw(nowx,nowy);
        add(wp.first,wp.second);
        nowx+=dx[tmp];
        nowy+=dy[tmp];
    }
    
    auto wp=gtw(nowx,nowy);
    add(wp.first,wp.second);
    
    publishpath();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}