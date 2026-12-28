/* SPDX-License-Identifier: GPL-3.0-or-later */
/* 主状态机：独立自主运行与遥控调车；不允许陈旧遥控油门继续驱动。
 * 所有UI编辑、Flash操作都只能在停机状态执行。 */
#include "sc_app.h"
#include "sc_board.h"
#include "sc_control.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
typedef enum { MENU,MONITOR,RECORD,EDIT,REPLAY,SETTINGS,MANUAL } Page;
static Page page=MENU,shown=(Page)-1;
static ScRoute route,backup;
static ScPose pose;
static ScFollower follower;
static uint32_t last_step,last_ui,last_gps,last_advance;
static unsigned target_previous;
static int recording,auto_run,manual_run,override,edit_mode,selection,menu,setting,gps_enabled;
static float maxspeed=SC_MAX_SPEED,spacing=SC_RECORD_SPACING,steer_kp=1.1f;
static int center=SC_SERVO_CENTER_US;
static int dirty;
static const char *status="READY";
static int gps_anchor;
static double gps_lat,gps_lon;
static float gps_yaw,gps_x,gps_y;
static float command_steer,command_throttle;
static int rc_armed;
static unsigned last_buttons,stable_buttons;static uint32_t button_since;
static const char *names[]={"Monitor","Record","Edit","Replay","Settings","Manual"};
static const char *params[]={"Speed m/s","Spacing m","Steer Kp","Center us","GPS correct","Speed Kp","Speed Ki"};
static float speed_kp=1.2f,speed_ki=0.3f;
static void stop(const char *why){
    recording=auto_run=manual_run=override=rc_armed=0;
    command_throttle=command_steer=0; sc_board_drive(0,0,0,center);status=why;
}
static int moving(void){return recording||auto_run||manual_run;}
static void to_page(Page p){page=p;dirty=1;}
static void reset_pose(void){sc_pose_reset(&pose); gps_anchor=0;last_gps=0;}
static float norm_rc(uint16_t v){float x=((float)v-SC_RC_CENTER)/SC_RC_SPAN;return fabsf(x)<0.06f?0:sc_clamp(x,-1,1);}
static void gps_correct(ScGps gps,uint32_t now){
    float east,north,dx,dy,err;
    if(!gps_enabled||!gps.valid||now-gps.tick>2500u||gps.tick==last_gps)return;
    last_gps=gps.tick;
    /* 没有磁罗盘时，GPS航迹角需要移动才可信。起点仍由用户对准。
     * 第一条可靠移动航迹只建立局部坐标锚点，不突变位置。 */
    if(!gps_anchor){
        if(gps.speed<0.25f||pose.speed<0.18f)return;
        gps_anchor=1;gps_lat=gps.lat;gps_lon=gps.lon;gps_x=pose.x;gps_y=pose.y;
        gps_yaw=SC_PI/2-gps.course*SC_PI/180.0f-pose.yaw;return;
    }
    north=(float)((gps.lat-gps_lat)*111319.49);
    east=(float)((gps.lon-gps_lon)*111319.49*cos(gps_lat*SC_PI/180.0));
    dx=gps_x+east*cosf(gps_yaw)+north*sinf(gps_yaw)-pose.x;
    dy=gps_y-east*sinf(gps_yaw)+north*cosf(gps_yaw)-pose.y;
    err=sqrtf(dx*dx+dy*dy);
    if(err<4.0f){pose.x+=sc_clamp(dx*0.10f,-0.12f,0.12f);pose.y+=sc_clamp(dy*0.10f,-0.12f,0.12f);}
}
static unsigned buttons(uint32_t now){
    unsigned raw=sc_board_buttons(),event=0;
    if(raw!=last_buttons){last_buttons=raw;button_since=now;}
    if(now-button_since>=25&&raw!=stable_buttons){event=raw&~stable_buttons;stable_buttons=raw;}
    return event;
}
static void go_record(void){
    if(!sc_board_ready()){status="NEED ENCODER/IMU";return;}
    backup=route; sc_route_reset(&route);reset_pose();
    sc_route_point(&route,0,0,0);recording=1;rc_armed=0;status="RECORDING";dirty=1;
}
static void begin_replay(uint32_t now){
    if(!sc_board_ready()||!SC_MOTOR_ENABLE||!sc_route_usable(&route)){status="CHECK ROUTE/DRIVE";return;}
    if(sqrtf(route.p[0].x*route.p[0].x+route.p[0].y*route.p[0].y)>0.15f){status="ORIGIN NOT ZERO";return;}
    reset_pose();sc_follow_begin(&follower);follower.speed.kp=speed_kp;follower.speed.ki=speed_ki;
    auto_run=1;last_advance=now;target_previous=1;rc_armed=0;status="AUTO RUN";dirty=1;
}
static void adjust(int direction){
    switch(setting){
    case 0:maxspeed=sc_clamp(maxspeed+direction*0.05f,0.10f,SC_MAX_SPEED);break;
    case 1:spacing=sc_clamp(spacing+direction*0.05f,0.05f,1);break;
    case 2:steer_kp=sc_clamp(steer_kp+direction*0.1f,0.1f,3);break;
    case 3:center=(int)sc_clamp((float)(center+direction*10),1400,1600);break;
    case 4:gps_enabled=!gps_enabled;break;
    case 5:speed_kp=sc_clamp(speed_kp+direction*0.1f,0,3);break;
    case 6:speed_ki=sc_clamp(speed_ki+direction*0.05f,0,1);break;
    }
}
/* K1上/减，K2下/加，K3确认/下一项，K4返回/急停。
 * 编辑模式使用K3依次切换选点、X、Y、插入、删除、保存。K4取消编辑。 */
static void key(unsigned k,uint32_t now){
    if(!k)return;
    dirty=1;
    if(moving()){
        if(k&8){ if(recording){sc_route_point(&route,pose.x,pose.y,0.03f);stop("REC STOP");}else stop("STOP"); }
        else if(recording&&(k&4)){sc_route_point(&route,pose.x,pose.y,0.03f);stop("REC STOP");}
        return;
    }
    if(page==MENU){
        if(k&1)menu=(menu+5)%6;
        if(k&2)menu=(menu+1)%6;
        if(k&4){to_page((Page)(menu+1));status="READY"; if(page==EDIT){backup=route;selection=0;edit_mode=0;}}
        return;
    }
    if(k&8){
        if(page==EDIT){route=backup;status="EDIT CANCEL";} to_page(MENU);return;
    }
    switch(page){
    case RECORD:
        if(k&4)go_record();
        if(k&1)status=sc_store_save(&route)?"SAVED":"SAVE LOCKED/FAIL";
        if(k&2){route=backup;status="UNDO RECORD";}
        break;
    case EDIT:
        if(k&4)edit_mode=(edit_mode+1)%7;
        if(k&3){
            int d=(k&1)?-1:1;
            switch(edit_mode){
            case 0:if(route.count)selection=(selection+d+(int)route.count)%(int)route.count;break;
            case 1:if(selection)sc_route_move(&route,selection,d*0.05f,0);break;
            case 2:if(selection)sc_route_move(&route,selection,0,d*0.05f);break;
            case 3:if(d>0&&sc_route_insert(&route,selection))selection++;break;
            case 4:if(route.count&&d>0&&selection>0&&sc_route_delete(&route,selection)&&selection>=(int)route.count)selection--;break;
            case 5:if(d>0){if(sc_store_save(&route)){backup=route;status="SAVED";}else{backup=route;status="RAM ONLY";}}break;
            case 6:if(d>0){sc_route_reset(&route);selection=0;status="CLEARED IN RAM";}break;
            }
        }break;
    case REPLAY: if(k&4)begin_replay(now);break;
    case SETTINGS: if(k&4)setting=(setting+1)%7;if(k&1)adjust(-1);if(k&2)adjust(1);break;
    case MANUAL: if((k&4)&&SC_MOTOR_ENABLE&&!SC_COMPETITION){manual_run=1;rc_armed=0;status="RC NEUTRAL";}break;
    case MONITOR:if(k&4)reset_pose();break;
    default:break;
    }
}
static void line(unsigned row,const char *s){ char buf[41]; unsigned w=sc_display_width()/8u,i;
    unsigned length=(unsigned)strlen(s);
    if(w>40)w=40;
    for(i=0;i<w;i++)buf[i]=i<length?s[i]:' ';
    buf[w]=0;
    sc_display_text(0,row*16,buf);
}
static void plot(void){
    unsigned i,width=sc_display_width(),height=sc_display_height(),x,y;float minx=0,maxx=0,miny=0,maxy=0,scale;
    if(height<=112||width<20)return;
    for(i=0;i<route.count;i++){ if(route.p[i].x<minx)minx=route.p[i].x;if(route.p[i].x>maxx)maxx=route.p[i].x;if(route.p[i].y<miny)miny=route.p[i].y;if(route.p[i].y>maxy)maxy=route.p[i].y;}
    scale=sc_clamp((width-8)/(sc_clamp(maxx-minx,0.1f,4000)),0,(height-104)/(sc_clamp(maxy-miny,0.1f,4000)));
    if(recording){
        /* 录制时固定尺度，避免轨迹不断缩放造成旧像素残留。超出视野的点仍记录。 */
        for(i=0;i<route.count;i++){
            int px=(int)(width/2)+ (int)(route.p[i].x*15.0f);
            int py=(int)((height+96)/2)- (int)(route.p[i].y*15.0f);
            if(px>1&&px<(int)width-1&&py>96&&py<(int)height-1)sc_display_point(px,py,0);
        }
        return;
    }
    for(i=0;i<route.count;i++){
        x=4+(unsigned)((route.p[i].x-minx)*scale);
        y=height-4-(unsigned)((route.p[i].y-miny)*scale);
        sc_display_point(x,y,(int)i==selection);
    }
}
static void display(ScRc rc,ScGps gps,uint32_t now){
    char s[64];unsigned i;
    /* 运动中只刷新文本，不整屏清除，减少阻塞；静止编辑时重画轨迹。 */
    if(shown!=page||(!moving()&&dirty)){sc_display_clear();shown=page;}
    if(page==MENU){
        line(0,"Smartcar TC264");for(i=0;i<6;i++){sprintf(s,"%c %s",i==(unsigned)menu?'>':' ',names[i]);line(i+1,s);}
    }else{
        line(0,names[page-1]);line(1,status);
        switch(page){
        case MONITOR:
            sprintf(s,"Yaw %+.1f deg",pose.yaw*180/SC_PI);line(2,s);sprintf(s,"Speed %.2f m/s",pose.speed);line(3,s);
            sprintf(s,"GPS:%s RC:%s",gps.valid&&now-gps.tick<2500?"OK":"--",rc.valid&&now-rc.tick<SC_RC_TIMEOUT_MS?"OK":"--");line(4,s);
            sprintf(s,"CH1:%u CH2:%u",rc.ch[0],rc.ch[1]);line(5,s);break;
        case RECORD:
            sprintf(s,"Points %u/%u",(unsigned)route.count,SC_ROUTE_MAX);line(2,s);
            sprintf(s,"Length %.2f m",sc_route_length(&route));line(3,s);line(4,recording?"K3/K4 stop":"K1 save K3 start");line(5,"K2 undo");
            plot();break;
        case EDIT:{const char *m[]={"Select","X +/-5cm","Y +/-5cm","K2 insert","K2 delete","K2 confirm/save","K2 clear route"};
            line(2,m[edit_mode]);sprintf(s,"Point %d/%u",selection+1,(unsigned)route.count);line(3,s);
            if(route.count){sprintf(s,"X %.2f Y %.2f",route.p[selection].x,route.p[selection].y);line(4,s);}line(5,"K3 mode K4 cancel");plot();break;}
        case REPLAY:
            sprintf(s,"Target %u/%u",follower.target,(unsigned)route.count);line(2,s);sprintf(s,"Error %.2f m",follower.error);line(3,s);sprintf(s,"Speed %.2f m/s",pose.speed);line(4,s);line(5,"K3 start K4 stop");break;
        case SETTINGS:
            line(2,params[setting]);switch(setting){
                case 0:sprintf(s,"%.2f",maxspeed);break;case 1:sprintf(s,"%.2f",spacing);break;case 2:sprintf(s,"%.2f",steer_kp);break;
                case 3:sprintf(s,"%d",center);break;case 4:sprintf(s,"%s",gps_enabled?"ON":"OFF");break;case 5:sprintf(s,"%.2f",speed_kp);break;default:sprintf(s,"%.2f",speed_ki);break;}
            line(3,s);line(4,"K1 - K2 +");line(5,"K3 next K4 back");break;
        case MANUAL:
            sprintf(s,"Steer %u",rc.ch[0]);line(2,s);sprintf(s,"Throttle %u",rc.ch[1]);line(3,s);line(4,"K3 arm K4 stop");line(5,SC_MOTOR_ENABLE?"DRIVE ENABLED":"DRIVE LOCKED");break;
        default:break;
        }
    }
    dirty=0;
}
void sc_app_init(void){
    sc_route_reset(&route);sc_store_load(&route);backup=route;
    sc_board_init();reset_pose();last_step=sc_ms();last_ui=last_step;dirty=1;
}
void sc_app_task(void){
    uint32_t now=sc_ms(),elapsed=now-last_step; ScRc rc;ScGps gps;float gyro,ds,dt,steer=0,throttle=0;
    int fresh,drive=0,result;
    sc_gps_process(now);gps=sc_gps_snapshot();rc=sc_board_rc();
    key(buttons(now),now);
    if(elapsed>=10){
        last_step=now;dt=elapsed*0.001f;
        if(!sc_board_sensor(&gyro,&ds)||elapsed>100){ if(moving())stop("SENSOR/TIME FAULT"); }
        else{
            sc_pose_step(&pose,gyro,ds,dt);if(moving())gps_correct(gps,now);
            if(recording&&sc_route_point(&route,pose.x,pose.y,spacing)<0)stop("ROUTE FULL");
            fresh=!SC_COMPETITION&&rc.valid&&now-rc.tick<SC_RC_TIMEOUT_MS;
            /* 自动回放启动必须由本机按键确认；CH3高电平才允许临时接管，掉线恢复自动。
             * 未启动自动时，遥控等待中位后才允许驱动；失联立即清除遥控命令。 */
            if(auto_run){
                result=sc_follow_step(&follower,&route,&pose,dt,maxspeed,steer_kp,&steer,&throttle);
                if(result<=0)stop(result==0?"FINISH":"PATH FAULT");
                else{
                    if(follower.target!=target_previous){target_previous=follower.target;last_advance=now;}
                    if(now-last_advance>20000)stop("POINT TIMEOUT");
                    else{
                        drive=1;
                        if(SC_RC_OVERRIDE_ENABLE&&fresh&&rc.ch[2]>1500){
                            override=1;steer=SC_RC_STEER_SIGN*norm_rc(rc.ch[0]);throttle=SC_RC_THROTTLE_SIGN*norm_rc(rc.ch[1]);status="RC OVERRIDE";
                            sc_pid_reset(&follower.speed);
                        }else if(override){override=0;status="AUTO RESUME";}
                    }
                }
            }else if((manual_run||recording)&&SC_MOTOR_ENABLE){
                if(!fresh){rc_armed=0;if(manual_run)stop("RC LOST");}
                else{
                    if(!rc_armed&&fabsf(norm_rc(rc.ch[1]))<0.08f)rc_armed=1;
                    if(rc_armed){drive=1;steer=SC_RC_STEER_SIGN*norm_rc(rc.ch[0]);throttle=SC_RC_THROTTLE_SIGN*norm_rc(rc.ch[1]);}
                }
            }
            if(drive){
                command_throttle+=sc_clamp(sc_clamp(throttle,0,1)-command_throttle,-0.15f,0.03f);
                command_steer+=sc_clamp(steer-command_steer,-0.12f,0.12f);
            }else{command_throttle=command_steer=0;}
            sc_board_drive(command_steer,command_throttle,drive,center);
        }
    }
    if(now-last_ui>=250u||dirty){last_ui=now;display(rc,gps,now);}
}
