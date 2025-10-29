//题目3.2-A*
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

double mapr = 0.0;// 地图分辨率
double mapx = 0.0;// 地图原点x
double mapy = 0.0;// 地图原点y
int bx = 0.0;// 当前x坐标位置
int by = 0.0;// 当前y坐标位置  
int w = 0;// 地图宽度（x）
int h = 0;// 地图高度（y）

int arr[1005][1005];
int pre[1005][1005];
int ex = 0.0;// 目标点x坐标
int ey = 0.0;// 目标点y坐标

double sx,sy;
double gx,gy;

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
   // cout<<1<<'\n';
    sx = msg->pose.pose.position.x;
    sy = msg->pose.pose.position.y;
    m3=true;
    //cout<<1<<"\n";
}


void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    //cout<<2<<'\n';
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
    //cout<<3<<"\n";
    gx = msg->pose.position.x;
    gy = msg->pose.position.y;
    m1=true;
    //cout<<3<<"\n";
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
int cost[1005][1005];
int xx,yy;
int nowx,nowy;
int dx[5]={0,0,-1,1};// right left up down
int dy[5]={1,-1,0,0};
bool vis[1005][1005];
stack<int> path;

void bfs(){
    dis[bx][by]=0;
    bf.push(dij{bx,by,abs(ex-bx)+abs(ey-by)});
    while(!bf.empty()){
        dij t=bf.top();
        bf.pop();
        nowx=t.x,nowy=t.y;
        if(vis[nowx][nowy]){
            continue;
        }
        vis[nowx][nowy]=1;
        if(nowx==ex&&nowy==ey){
            break;
        }
        for(int i=0;i<=3;i++){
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

void publishpath(){
    auto path_msg = std::make_shared<nav_msgs::msg::Path>();
    //path_msg->header.stamp = 1;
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
    auto node = std::make_shared<rclcpp::Node>("bfs_node");
    //printf("Yes0\n");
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
    //printf("Yes1\n");
    memset(dis,0x3F,sizeof(dis));
    //printf("%d %d\n",w,h);
    //printf("%d %d %d %d\n",bx,by,ex,ey);
    //for(int i=0;i<h;i++){
    //    for(int j=0;j<w;j++){
    //        printf("%d ",arr[i][j]);
    //    }
    //    cout<<"\n";
    //}
    //cout<<dis[0][0]<<"\n";
    bfs();
    nowx=ex,nowy=ey;
    while(nowx!=bx||nowy!=by){
        //cout<<nowx<<' '<<nowy<<" "<<pre[nowx][nowy]<<"\n";
        path.push(pre[nowx][nowy]);
        xx=nowx,yy=nowy;
        nowx-=dx[pre[xx][yy]];
        nowy-=dy[pre[xx][yy]];
    }
    //printf("Yes2\n");
    path_pub=node->create_publisher<nav_msgs::msg::Path>("/path",10);
    nowx=bx,nowy=by;
    int tmp;
    while(!path.empty()){
        tmp=path.top();
        path.pop();
        auto wp=gtw(nowx,nowy);
        add(wp.first,wp.second);
        //cout<<nowx<<' '<<nowy<<" "<<wp.first<<" "<<wp.second<<"\n";
        nowx+=dx[tmp];
        nowy+=dy[tmp];
    }
    auto wp=gtw(nowx,nowy);
    add(wp.first,wp.second);
    //printf("Yes3\n");
    publishpath();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
