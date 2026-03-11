#include<ros/ros.h>
#include <std_msgs/Float64.h>
#include<actionlib/client/simple_action_client.h>
#include<move_base_msgs/MoveBaseAction.h>
#include<sensor_msgs/Image.h>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/dnn/dnn.hpp>
using namespace std;
using namespace ros;
using namespace cv;
using namespace cv::dnn;
typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;
const string goalA[5]={"雌雌雌","雌雄雌","雄雌雌","雄雄雌","雄雄雄"},goalB[7]={"雌雌雌","雌雌雄","雌雄雌","雌雄雄","雄雌雄","雄雄雌"};
Net netA=readNetFromONNX("/home/jyc/exam_ws/src/my_robot_description/src/bestA.onnx");
Net netB=readNetFromONNX("/home/jyc/exam_ws/src/my_robot_description/src/bestB.onnx");
bool sign=false;
void cameraInfoCallbackA(const sensor_msgs::ImageConstPtr& msg)
{
	int i,j,n=0;
	Mat cv_image=cv_bridge::toCvShare(msg,"bgr8")->image;
	cvtColor(cv_image,cv_image,COLOR_BGR2RGB);
	cv_image=blobFromImage(cv_image,1.0/255.0, Size(640, 640), Scalar(0, 0, 0),false,false);
	netA.setInput(cv_image);
	Mat result=netA.forward();
	float *result_position=(float *)result.data;
    for(i=0;i<result.total()/10;i++)
   	{
    	if(result_position[4]>0.6)
    	{
         	int k=0;
         	float l=0;
         	for(j=5;j<10;j++)
           		if(result_position[j]>l)
        		{
           			k=j;
           			l=result_position[j];
           		}
           	if(result_position[4]*l>0.5)
           	{
           		cout<<goalA[k-5];
				sign=true;
        		n++;
        	}
		}
		if(sign) break;
		result_position+=10;
   	}
}
void cameraInfoCallbackB(const sensor_msgs::ImageConstPtr& msg)
{
	int i,j,n=0;
	Mat cv_image=cv_bridge::toCvShare(msg,"bgr8")->image;
	cvtColor(cv_image,cv_image,COLOR_BGR2RGB);
	cv_image=blobFromImage(cv_image,1.0/255.0, Size(640, 640), Scalar(0, 0, 0),false,false);
	netB.setInput(cv_image);
	Mat result=netB.forward();
	float *result_position=(float *)result.data;
    for(i=0;i<result.total()/12;i++)
   	{
    	if(result_position[4]>0.4)
    	{
         	int k=0;
         	float l=0;
         	for(j=5;j<12;j++)
           		if(result_position[j]>l)
        		{
           			k=j;
           			l=result_position[j];
           		}
           	if(result_position[4]*l>0.4)
           	{
           		cout<<goalB[k-5];
				sign=true;
        		n++;
        	}
		}
		if(sign) break;
		result_position+=12;
   	}
}
int main(int argc,char **argv)
{
	init(argc,argv,"xiaoche");
	NodeHandle n,node1,node2,node3,node4,node5,node6,node7,node8,node9,node10,node11,node12,node13,node14,node15,nh1,nh2,nh3;
	Publisher pub1=nh1.advertise<std_msgs::Float64>("/arm_base_joint_controller/command", 10);
	Publisher pub2=nh2.advertise<std_msgs::Float64>("/big_arm_joint_controller/command", 10);
	Publisher pub3=nh3.advertise<std_msgs::Float64>("/small_arm_joint_controller/command", 10);
	MoveBaseClient ac("move_base",true);
	ac.waitForServer(Duration(10));
	move_base_msgs::MoveBaseGoal goal;
	std_msgs::Float64 msg1,msg2,msg3;
	Rate rate(10);
	goal.target_pose.header.frame_id="map";
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.x=-0.25;
	goal.target_pose.pose.position.y=0.4;
	goal.target_pose.pose.orientation.z=0.7071;
	goal.target_pose.pose.orientation.w=0.7071;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
    msg1.data=-1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	rate.sleep();
	sign=false;
	cout<<"A1:";
	Subscriber camera_sub1=node1.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	//Time start_time=Time::now();
	//Duration target_duration(0.5);
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	msg1.data=1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	sign=false;
	cout<<endl<<"A2:";
	Subscriber camera_sub2=node2.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1.1;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	msg1.data=-1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	cout<<endl<<"A3:";
	sign=false;
	Subscriber camera_sub3=node3.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	msg1.data=1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	cout<<endl<<"A4:";
	sign=false;
	Subscriber camera_sub4=node4.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1.7;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	msg1.data=-1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	cout<<endl<<"A5:";
	sign=false;
	Subscriber camera_sub12=node12.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	msg1.data=1.57;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	sign=false;
	cout<<endl<<"A6:";
	Subscriber camera_sub5=node5.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackA);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	/*goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=2.35;
	goal.target_pose.pose.orientation.w=1;
	goal.target_pose.pose.orientation.z=0;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.x=0.9;
	goal.target_pose.pose.position.y=2.2;
	goal.target_pose.pose.orientation.z=-0.7071;
	goal.target_pose.pose.orientation.w=0.7071;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(480));
	msg1.data=0;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	msg2.data=-0.6;
    pub2.publish(msg2);
    spinOnce();
	rate.sleep();
	msg3.data=-0.2;
	pub3.publish(msg3);
    spinOnce();
	rate.sleep();
	//msg3.data=-0.8;
    //pub3.publish(msg3);
    //spinOnce();
	//rate.sleep();
	sign=false;
	cout<<endl<<"B1:";
	Subscriber camera_sub6=node6.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1.5;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"B2:";
	Subscriber camera_sub7=node7.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=0.7;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"B3:";
	Subscriber camera_sub8=node8.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=-0.2;
	goal.target_pose.pose.orientation.w=0.7071;
	goal.target_pose.pose.orientation.z=0.7071;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"B4:";
	Subscriber camera_sub9=node9.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=0.5;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"B5:";
	Subscriber camera_sub10=node10.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1.4;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"B6:";
	Subscriber camera_sub11=node11.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=2.2;
	goal.target_pose.pose.orientation.w=1;
	goal.target_pose.pose.orientation.z=0;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.x=2.5;
	goal.target_pose.pose.orientation.w=0.7071;
	goal.target_pose.pose.orientation.z=-0.7071;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1.6;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	msg1.data=-1.75;
    pub1.publish(msg1);
    spinOnce();
	rate.sleep();
	msg2.data=0.9;
    pub2.publish(msg2);
    spinOnce();
	rate.sleep();
	msg3.data=-0.7;
    pub3.publish(msg3);
    spinOnce();
	rate.sleep();
	sign=false;
	cout<<endl<<"C1:";
	Subscriber camera_sub13=node13.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=1;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"C2:";
	Subscriber camera_sub14=node14.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.y=0.4;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	sign=false;
	cout<<endl<<"C3:";
	Subscriber camera_sub15=node15.subscribe("/camera/rgb/image_raw",10,cameraInfoCallbackB);
	/*start_time=Time::now();
	while(1)
	{*/
	while(!sign)
	{
		spinOnce();
		rate.sleep();
	}
	/*	if((Time::now()-start_time)>=target_duration) break;
		Duration(0.1).sleep();
	}*/
	goal.target_pose.header.stamp=Time::now();
	goal.target_pose.pose.position.x=2.5;
	goal.target_pose.pose.position.y=0;
	ac.sendGoal(goal);
	ac.waitForResult(Duration(240));
	return 0;
 } 
