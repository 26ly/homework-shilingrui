#include<rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp> 
#include "ly_msgs/msg/input.hpp"
#include<bits/stdc++.h>

using namespace std;
// auto input_x=std_msgs::msg::Float32();
// auto input_y=std_msgs::msg::Float32();
// auto input_theta=std_msgs::msg::Float32();
// auto input_tx=std_msgs::msg::Float32();
// auto input_ty=std_msgs::msg::Float32();

double x,y,angle,tx,ty;
double cosa,sina;
bool message_received=false;

struct kkkkk{
    double arr[5][5];
}ju[10];

kkkkk operator*(kkkkk a,kkkkk b){
    kkkkk c;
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

void getdata(const ly_msgs::msg::Input::SharedPtr msg) {
    x = msg->x;
    y = msg->y;
    angle = msg->theta;
    tx = msg->tx;
    ty = msg->ty;
    message_received = true;  
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("max_node");
    auto pub_x1=node->create_publisher<std_msgs::msg::Float32>("/ly/output_x1",10);
    auto pub_x2=node->create_publisher<std_msgs::msg::Float32>("/ly/output_x2",10);
    auto pub_y1=node->create_publisher<std_msgs::msg::Float32>("/ly/output_y1",10);
    auto pub_y2=node->create_publisher<std_msgs::msg::Float32>("/ly/output_y2",10);
    auto subscription=node->create_subscription<ly_msgs::msg::Input>("ly/Input",10,getdata);
    //printf("Yes1\n");
    while (!message_received && rclcpp::ok()) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    cosa=cos(angle/180*acos(-1));
    sina=sin(angle/180*acos(-1));
  //  cout<<cosa<<" "<<sina<<"\n";
    //printf("Yes2\n");
    auto output_x1=std_msgs::msg::Float32();
    auto output_x2=std_msgs::msg::Float32();
    auto output_y1=std_msgs::msg::Float32();
    auto output_y2=std_msgs::msg::Float32();
    //printf("Yes3\n");
    ju[1].arr[1][1]=x,ju[1].arr[1][2]=y,ju[1].arr[1][3]=1;
    ju[2].arr[1][1]=cosa,ju[2].arr[2][1]=-sina,ju[2].arr[3][1]=tx,ju[2].arr[1][2]=sina,ju[2].arr[2][2]=cosa,ju[2].arr[3][2]=ty,ju[2].arr[1][3]=0,ju[2].arr[2][3]=0,ju[2].arr[3][3]=1;
    ju[3].arr[1][1]=cosa,ju[3].arr[2][1]=-sina,ju[3].arr[3][1]=0,ju[3].arr[1][2]=sina,ju[3].arr[2][2]=cosa,ju[3].arr[3][2]=0,ju[3].arr[1][3]=ju[3].arr[2][3]=1,ju[3].arr[3][3]=1;
    ju[4].arr[1][1]=1,ju[4].arr[2][1]=0,ju[4].arr[3][1]=tx,ju[4].arr[1][2]=0,ju[4].arr[2][2]=1,ju[4].arr[3][2]=ty,ju[4].arr[1][3]=0,ju[4].arr[2][3]=0,ju[4].arr[3][3]=1;
    ju[5]=ju[1]*ju[2];
    //printf("%.2lf %.2lf ",ju[5].arr[1][1],ju[5].arr[1][2]);
    output_x1.data=ju[5].arr[1][1];
    output_y1.data=ju[5].arr[1][2];
    ju[5]=ju[1]*ju[4];
    ju[5]=ju[5]*ju[3];
    //printf("%.2lf %.2lf",ju[5].arr[1][1],ju[5].arr[1][2]); 
    output_x2.data=ju[5].arr[1][1];
    output_y2.data=ju[5].arr[1][2];
    //printf("Yes3\n");
    pub_x1->publish(output_x1);
    pub_y1->publish(output_y1);
    pub_x2->publish(output_x2);
    pub_y2->publish(output_y2);
    //printf("Yes4\n");
    // while(rclcpp::ok()){
    //     pub_x1->publish(output_x1);
    //     pub_y1->publish(output_y1);
    //     pub_x2->publish(output_x2);
    //     pub_y2->publish(output_y2);
    //     //rclcpp::spin(node);//
    //     //rclcpp::shutdown();//
    // }
    rclcpp::spin(node);//
    rclcpp::shutdown();//
    return 0;
}
