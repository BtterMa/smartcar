#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#include <imm.h>
#include <opencv2/opencv.hpp>
#include "highgui.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "replay_support.h"
#include "image.h"

namespace {
struct Frame { int number; std::wstring name; };
std::vector<Frame> frames;
std::vector<int> starts;
std::wstring data_dir, project_dir, output_dir;
int last_frame = -1;
bool fill_road = true, jumping = false;
std::string jump_text, message;
uint8_t saved_overlay[CAMERA_H][CAMERA_W];
int probe_x=-1,probe_y=-1;
HWND original_handle=nullptr,current_handle=nullptr;

/* 取得路径的上一级目录。 */
std::wstring parent(const std::wstring &s) {
    auto pos = s.find_last_of(L"\\/");
    return pos == std::wstring::npos ? L"" : s.substr(0, pos);
}
/* 检查路径是否为现有文件夹。 */
bool directory(const std::wstring &p) {
    DWORD attr = GetFileAttributesW(p.c_str());
    return attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY);
}
/* 向上查找默认采图数据目录。 */
bool discover(std::wstring root) {
    for (int i = 0; i < 8 && !root.empty(); ++i, root = parent(root)) {
        std::wstring candidate = root + L"\\03_采图数据\\11-02_merged";
        if (directory(candidate)) { data_dir = candidate; return true; }
    }
    return false;
}
/* 以宽字符路径打开文件。 */
FILE *open_file(const std::wstring &path, const wchar_t *mode) {
    return _wfopen(path.c_str(), mode);
}
/* 读取并校验一帧原始灰度数据。 */
bool read_frame(int index, uint8_t *pixels) {
    FILE *f = open_file(data_dir + L"\\" + frames[index].name, L"rb");
    if (!f) { message = "ERROR: cannot open frame"; return false; }
    size_t n = fread(pixels, 1, CAMERA_H * CAMERA_W, f);
    bool ok = n == CAMERA_H * CAMERA_W && fgetc(f) == EOF && !ferror(f);
    fclose(f);
    if (!ok) message = "ERROR: expected 188 x 120 raw gray";
    return ok;
}
/* 返回帧所在的连续采图片段。 */
int segment(int index) {
    return int(std::upper_bound(starts.begin(), starts.end(), index) - starts.begin()) - 1;
}
/* 计算近端加权中线偏差。 */
double lane_error() {
    double sum = 0, weight = 0;
    for (int y = 45; y <= NEAR_LINE; ++y) if (mid_line[y] != MISS) {
        double w = (y - 40.0);
        sum += (mid_line[y] - (CAMERA_W-1)*0.5) * w;
        weight += w;
    }
    return weight ? sum / weight : 0;
}
/* 在结果画布上绘制一行状态文字。 */
void label(IplImage *im, const std::string &s, int y, double scale = 0.32) {
    CvFont font;
    cvInitFont(&font, CV_FONT_HERSHEY_SIMPLEX, scale, scale, 0, 1, CV_AA);
    cvPutText(im, s.c_str(), cvPoint(5,y), &font, cvScalar(180,35,20));
}
/* 编码并保存支持中文路径的图片。 */
bool write_png(const std::wstring &p, const cv::Mat &im) {
    std::vector<uchar> bytes;
    if (!cv::imencode(".png", im, bytes)) return false;
    FILE *f = open_file(p,L"wb");
    if (!f) return false;
    bool ok = fwrite(bytes.data(),1,bytes.size(),f) == bytes.size();
    if (fclose(f)) ok = false;
    return ok;
}
// 与主窗口采用相同配色和五个按钮，保证批量导出与交互显示一致。
cv::Mat render() {
    cv::Mat im(CAMERA_H+80, CAMERA_W+80, CV_8UC3, cv::Scalar(255,255,255));
    const cv::Vec3b palette[] = {{0,0,0},{255,255,255},{255,0,0},
        {0,255,0},{0,0,255},{100,100,100},{255,0,255}};
    for (int y=0;y<CAMERA_H;++y) for (int x=0;x<CAMERA_W;++x)
        im.at<cv::Vec3b>(y,x)=palette[replay_pixel(y,x,1)];
    const char *buttons[]={"start","midline","turn_to","draw","restart"};
    for(int b=0;b<5;++b) {
        cv::rectangle(im,cv::Rect(CAMERA_W+10,5+b*20,50,15),cv::Scalar(0,0,0),CV_FILLED);
        cv::putText(im,buttons[b],cv::Point(CAMERA_W+10,15+b*20),CV_FONT_HERSHEY_SIMPLEX,
                    0.4,cv::Scalar(255,0,0),1);
    }
    IplImage header;
    cvInitImageHeader(&header,cvSize(im.cols,im.rows),IPL_DEPTH_8U,3);
    cvSetData(&header,im.data,(int)im.step);
    replay_status(&header,0);
    return im;
}
/* 导出指定帧的原图、结果和并排预览。 */
bool export_frame(int index) {
    IplImage *original = nullptr;
    if (!replay_load(index,&original,&image_Buffer_0[0][0])) return false;
    cv::Mat raw=cv::cvarrToMat(original), current=render(), left, right;
    cv::cvtColor(raw,left,CV_GRAY2BGR);
    cv::resize(left,left,cv::Size(),4,4,cv::INTER_NEAREST);
    cv::resize(current,right,cv::Size(),3,3,cv::INTER_NEAREST);
    cv::Mat combined(650,left.cols+right.cols+32,CV_8UC3,cv::Scalar(238,238,238));
    left.copyTo(combined(cv::Rect(8,40,left.cols,left.rows)));
    right.copyTo(combined(cv::Rect(left.cols+24,40,right.cols,right.rows)));
    cv::putText(combined,"Original",cv::Point(8,26),0,0.65,cv::Scalar(30,30,30),1,CV_AA);
    cv::putText(combined,"Current",cv::Point(left.cols+24,26),0,0.65,cv::Scalar(30,30,30),1,CV_AA);
    wchar_t name[80]; swprintf_s(name,L"\\frame_%06d",frames[index].number);
    std::wstring base=output_dir+name;
    bool ok=write_png(base+L"_original.png",raw) && write_png(base+L"_current.png",current)
         && write_png(base+L"_preview.png",combined);
    cvReleaseImage(&original);
    return ok;
}
/* 收集巡线和事件状态以校验跳帧回放的一致性。 */
std::vector<uint8_t> result_bytes() {
    std::vector<uint8_t> r;
    r.insert(r.end(),&IMG[0][0],&IMG[0][0]+CAMERA_H*CAMERA_W);
    r.insert(r.end(),&road_mask[0][0],&road_mask[0][0]+CAMERA_H*CAMERA_W);
    r.insert(r.end(),mid_line,mid_line+CAMERA_H);
    r.insert(r.end(),left_line,left_line+CAMERA_H);
    r.insert(r.end(),right_line,right_line+CAMERA_H);
    r.push_back(threshold);r.push_back((uint8_t)image_get_cross_state());
    r.push_back((uint8_t)image_get_zebra_state());
    r.push_back((uint8_t)image_get_zebra_count());
    r.push_back((uint8_t)(image_get_zebra_count() >> 8));
    r.push_back((uint8_t)image_get_protection_state());
    r.push_back((uint8_t)image_get_stop_reason());
    return r;
}
/* 逐帧检查中线有效性与跳帧回放的一致性。 */
int batch_check() {
    FILE *f=open_file(output_dir+L"\\replay.csv",L"wb");
    if(!f)return 3;
    fprintf(f,"index,frame,segment,threshold,valid_rows,cross_state,error,off_white,max_jump,zebra_state,zebra_count,protection_state,stop_reason\n");
    IplImage *im=nullptr;
    int empty=0, outside=0, worst_jump=0, resets=0;
    const int candidates[]={0,318,319,1030,1031,1228,1573,1770,2219};
    std::vector<int> targets;
    for(int n:candidates)if(n<replay_frame_count())targets.push_back(n);
    std::vector<std::vector<uint8_t>> expected;
    for(int i=0;i<(int)frames.size();++i) {
        if(!replay_load(i,&im,&image_Buffer_0[0][0])) { fclose(f);cvReleaseImage(&im);return 4; }
        int off=0,jump=0,prev=-1;
        for(int y=NEAR_LINE;y>=FAR_LINE;--y) if(mid_line[y]!=MISS) {
            if(mid_line[y]>=CAMERA_W || !binary_image[y][mid_line[y]]) ++off;
            if(prev==y+1)jump=std::max(jump,abs(int(mid_line[y])-int(mid_line[prev])));
            prev=y;
        }
        if(!image_get_valid_rows())++empty;
        outside+=off;worst_jump=std::max(worst_jump,jump);
        if(std::binary_search(starts.begin(),starts.end(),i))++resets;
        fprintf(f,"%d,%d,%d,%u,%d,%d,%.3f,%d,%d,%d,%d,%d,%d\n",i,frames[i].number,segment(i)+1,
            threshold,image_get_valid_rows(),image_get_cross_state(),lane_error(),off,jump,
            image_get_zebra_state(),image_get_zebra_count(),image_get_protection_state(),image_get_stop_reason());
        if(std::find(targets.begin(),targets.end(),i)!=targets.end())
            expected.push_back(result_bytes());
    }
    fclose(f);
    int mismatches=0;
    
    for(int t=int(expected.size())-1;t>=0;--t) {
        if(!replay_load(targets[t],&im,&image_Buffer_0[0][0]) || result_bytes()!=expected[t])++mismatches;
    }
    cvReleaseImage(&im);
    f=open_file(output_dir+L"\\checks.txt",L"wb");
    if(!f)return 3;
    fprintf(f,"frames=%zu\nsegments=%d\nempty_frames=%d\nmidpoints_on_black=%d\nmax_adjacent_jump=%d\nseek_mismatches=%d\n",
        frames.size(),resets,empty,outside,worst_jump,mismatches);
    fclose(f);
    printf("frames=%zu segments=%d empty=%d off_white=%d max_jump=%d seek_mismatches=%d\n",
        frames.size(),resets,empty,outside,worst_jump,mismatches);
    return outside || mismatches ? 5 : 0;
}
}

/* 返回已发现的采图帧总数。 */
int replay_frame_count(void) { return (int)frames.size(); }
/* 按时间顺序处理新帧，跳转时重放必要历史。 */
bool replay_load(int index,IplImage **original,uint8_t *pixels) {
    if(index<0||index>=replay_frame_count()||!pixels)return false;
    if(index!=last_frame) {
        int first=last_frame+1;
        if(last_frame<0||index<last_frame||segment(index)!=segment(last_frame)) {
            image_reset(); first=starts[segment(index)];
        }
        for(int n=first;n<=index;++n) {
            if(!read_frame(n,pixels)) {
                memset(pixels,0,CAMERA_H*CAMERA_W);
                fullBuffer=pixels;image_main();last_frame=-1;
                if(original && *original)cvZero(*original);
                return false;
            }
            fullBuffer=pixels; image_main(); last_frame=n;
        }
        memcpy(saved_overlay,IMG,sizeof(IMG));
        message.clear();
    }
   
    memcpy(IMG,saved_overlay,sizeof(IMG));
    probe_x=probe_y=-1;
    if(original) {
        if(!*original)*original=cvCreateImage(cvSize(CAMERA_W,CAMERA_H),IPL_DEPTH_8U,1);
        for(int y=0;y<CAMERA_H;++y)memcpy((*original)->imageData+y*(*original)->widthStep,
            pixels+y*CAMERA_W,CAMERA_W);
    }
    return true;
}
/* 返回当前显示模式下的像素颜色。 */
uint8_t replay_pixel(int row,int x,int lines) {
    if(row>NEAR_LINE)return black;
    if(!lines)return binary_image[row][x];
    uint8_t v=IMG[row][x];
    return v==white && fill_road && road_mask[row][x] ? purple : v;
}
/* 绘制帧号、识别状态、保护状态与操作提示。 */
void replay_status(IplImage *canvas,int playing) {
    cvRectangle(canvas,cvPoint(0,CAMERA_H),cvPoint(canvas->width-1,canvas->height-1),
                cvScalar(255,255,255),CV_FILLED);
    char s[160];
    sprintf_s(s,"picture %d / %d  %s",last_frame,replay_frame_count()-1,playing?"PLAY":"PAUSE");
    label(canvas,s,134,0.38);
    sprintf_s(s,"T:%u  valid:%d  segment:%d  cross:%d",threshold,image_get_valid_rows(),
        last_frame>=0?segment(last_frame)+1:0,image_get_cross_state());label(canvas,s,148);
    if(jumping)label(canvas,"Jump: "+jump_text+"_  Enter / Esc",160);
    else if(!message.empty())label(canvas,message,160);
    else if(probe_x>=0) {
        sprintf_s(s,"x:%d y:%d gray:%u",probe_x,probe_y,image_Buffer_0[probe_y][probe_x]);
        label(canvas,s,160);
    }
    else {sprintf_s(s,"offset:%+.1f px   F: road fill",lane_error());label(canvas,s,160);}
    const char *zebra[]={"NO","CHECK","YES"};
    const char *protect[]={"OK","CHECK","STOP"};
    const char *reason[]={"","NO INPUT","BLANK","LOST"};
    sprintf_s(s,"zebra:%s #%d  safety:%s %s",zebra[image_get_zebra_state()],
        image_get_zebra_count(),protect[image_get_protection_state()],reason[image_get_stop_reason()]);
    label(canvas,s,171);
    label(canvas,"Space: play  A/D: prev/next  G: jump",183);
    label(canvas,"M: lines  R: restart  P: save  Esc: exit",195);
}
/* 设置窗口大小、位置、标题和输入方式。 */
void replay_setup_windows(void) {
    int sw=GetSystemMetrics(SM_CXSCREEN),sh=GetSystemMetrics(SM_CYSCREEN);
    int scale=std::max(1,std::min(3,(sw-70)/(CAMERA_W*2+80)));
    scale=std::min(scale,std::max(1,(sh-130)/(CAMERA_H+80)));
    int original_scale=scale+1;
    if(CAMERA_W*original_scale+(CAMERA_W+80)*scale+70>sw)original_scale=scale;
    cvResizeWindow("Original",CAMERA_W*original_scale,CAMERA_H*original_scale);
    cvResizeWindow("Current",(CAMERA_W+80)*scale,(CAMERA_H+80)*scale);
    cvMoveWindow("Original",15,45);cvMoveWindow("Current",35+CAMERA_W*original_scale,45);
    HWND a=(HWND)cvGetWindowHandle("Original"),b=(HWND)cvGetWindowHandle("Current");
    original_handle=a;current_handle=b;
    if(a)SetWindowTextW(GetParent(a),L"原图");
    if(b)SetWindowTextW(GetParent(b),L"当前图 — 赛道边界与中线");
    // 回放使用字母快捷键，关闭窗口输入法以避免按键被截获。
    if(a){ImmAssociateContext(a,nullptr);ImmAssociateContext(GetParent(a),nullptr);}
    if(b){ImmAssociateContext(b,nullptr);ImmAssociateContext(GetParent(b),nullptr);}
}
/* 检查两个回放窗口是否仍然打开。 */
bool replay_windows_open(void) { return IsWindow(original_handle)&&IsWindow(current_handle); }
/* 进入帧号输入模式。 */
void replay_begin_jump(void) { jumping=true;jump_text.clear(); }
/* 返回当前是否正在输入跳转帧号。 */
bool replay_is_jumping(void) { return jumping; }
/* 处理帧号输入并返回有效跳转目标。 */
int replay_jump_key(int key,int current) {
    if(!jumping && (key=='g'||key=='G')) {replay_begin_jump();return -2;}
    if(!jumping)return -1;
    if(key==27){jumping=false;return -2;}
    if(key>= '0'&&key<='9'&&jump_text.size()<7)jump_text.push_back((char)key);
    if(key==8&&!jump_text.empty())jump_text.pop_back();
    if(key==13||key==10) {
        if(jump_text.empty()){jumping=false;return current;}
        int target=atoi(jump_text.c_str());
        if(target>=0&&target<replay_frame_count()){jumping=false;return target;}
        message="Frame out of range";jump_text.clear();
    }
    return -2;
}
/* 切换入口连通道路的填色显示。 */
void replay_toggle_fill(void) { fill_road=!fill_road; }
/* 记录待显示灰度值的像素位置。 */
void replay_probe(int x,int y) {
    if(x>=0&&x<CAMERA_W&&y>=0&&y<CAMERA_H){probe_x=x;probe_y=y;message.clear();}
}
/* 保存当前原图和处理结果。 */
void replay_save(IplImage *original,IplImage *current) {
    if(!original||!current)return;
    wchar_t prefix[80];swprintf_s(prefix,L"\\saved_%06d_%llu",last_frame,GetTickCount64());
    bool ok=write_png(output_dir+prefix+L"_original.png",cv::cvarrToMat(original)) &&
        write_png(output_dir+prefix+L"_current.png",cv::cvarrToMat(current));
    message=ok?"Saved to validation folder":"ERROR saving PNG";
}
/* 初始化数据目录、连续片段和命令行回放功能。 */
int replay_init(int,char **) {
    
    int argc=0;LPWSTR *argv=CommandLineToArgvW(GetCommandLineW(),&argc);
    wchar_t exe[MAX_PATH];GetModuleFileNameW(nullptr,exe,MAX_PATH);
    project_dir=parent(exe);
    for(int i=0;i<5&&!directory(project_dir+L"\\source_snapshot");++i)project_dir=parent(project_dir);
    if(project_dir.empty())project_dir=parent(exe);
    output_dir=project_dir+L"\\validation";
    bool check=false;std::vector<int> exports;
    for(int i=1;i<argc;++i) {
        std::wstring arg=argv[i];
        if(arg==L"--data"&&i+1<argc)data_dir=argv[++i];
        else if(arg==L"--out"&&i+1<argc)output_dir=argv[++i];
        else if(arg==L"--check")check=true;
        else if(arg==L"--export"&&i+1<argc) {
            std::wstring list=argv[++i];size_t at=0;
            do {size_t end=list.find(L',',at);exports.push_back(_wtoi(list.substr(at,end-at).c_str()));
                if(end==std::wstring::npos)break;at=end+1;}while(at<list.size());
        } else {
            fwprintf(stderr,L"Usage: SmartCarImage [--data DIR] [--check] [--export N,N,...] [--out DIR]\n");
            LocalFree(argv);return 2;
        }
    }
    LocalFree(argv);
    if(data_dir.empty()) {
        wchar_t cwd[32768];GetCurrentDirectoryW(32768,cwd);
        if(!discover(parent(exe))&&!discover(cwd)) {
            MessageBoxW(nullptr,L"未找到采图目录。请用 --data 指定包含 frame_*.gray 的文件夹。",L"赛道可视化",MB_ICONERROR);return 2;
        }
    }
    WIN32_FIND_DATAW entry;HANDLE h=FindFirstFileW((data_dir+L"\\frame_*.gray").c_str(),&entry);
    if(h!=INVALID_HANDLE_VALUE) {
        do {int n=-1;wchar_t tail=0;
            if(!(entry.dwFileAttributes&FILE_ATTRIBUTE_DIRECTORY)&&
                swscanf_s(entry.cFileName,L"frame_%d.gray%c",&n,&tail,1)==1&&n>=0)
                frames.push_back({n,entry.cFileName});
        }while(FindNextFileW(h,&entry));FindClose(h);
    }
    /* 按采图编号比较，恢复帧的时间顺序。 */
    std::sort(frames.begin(),frames.end(),[](const Frame&a,const Frame&b){return a.number<b.number;});
    if(frames.empty()){fprintf(stderr,"No raw frames found.\n");return 2;}
    starts.push_back(0);
    FILE *f=open_file(data_dir+L"\\sequence_starts.txt",L"rb");
    if(f){int n;while(fscanf_s(f,"%d",&n)==1) {
        /* 比较帧编号，定位连续片段的起始帧。 */
        auto it=std::lower_bound(frames.begin(),frames.end(),n,[](const Frame&a,int b){return a.number<b;});
        if(it!=frames.end()&&it->number==n)starts.push_back(int(it-frames.begin()));
    }fclose(f);}
    // 文件缺失同样视为采图时间不连续。
    for(int i=1;i<replay_frame_count();++i)if(frames[i].number!=frames[i-1].number+1)starts.push_back(i);
    std::sort(starts.begin(),starts.end());starts.erase(std::unique(starts.begin(),starts.end()),starts.end());
    CreateDirectoryW(output_dir.c_str(),nullptr);
    if(!directory(output_dir)){fprintf(stderr,"Cannot create output directory.\n");return 3;}
    image_reset();fullBuffer=&image_Buffer_0[0][0];
    if(check){int code=batch_check();if(code)return code;}
    for(int i:exports)if(i<0||i>=replay_frame_count()||!export_frame(i))return 4;
    return check||!exports.empty()?0:-1;
}
