// rast 场景.bin 相机.txt：软件光栅化，给本地预览和合成图像用。每行相机：模式 宽 高 fx fy cx cy R(9,相机->世界,按行) t(3) 输出文件
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <omp.h>
struct V3 { float x, y, z; };
static V3 operator-(V3 a, V3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
static V3 operator+(V3 a, V3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
static V3 operator*(V3 a, float s) { return {a.x*s,a.y*s,a.z*s}; }
static float dot(V3 a, V3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
struct Mat { float rgb[3]; int tex; float temp; float shine; int cast; float alpha; };
struct Tri { V3 p[3], n[3]; float uv[6]; int mat; };
struct Tex { int w, h; std::vector<std::vector<float>> mip; std::vector<int> mw, mh; };
struct Scene { std::vector<Mat> mats; std::vector<Tri> tris; std::vector<Tex> texs; float sky[3], sun[3], ambient, amb_temp; };
static Scene S;
static void load(const char* f) {
  std::ifstream i(f, std::ios::binary); if (!i) { fprintf(stderr,"打不开场景 %s\n",f); exit(1); } int n; auto rd=[&](void* p, size_t k){ i.read((char*)p,k); };
  rd(S.sky,12); rd(S.sun,12); rd(&S.ambient,4); rd(&S.amb_temp,4);
  rd(&n,4); S.mats.resize(n); rd(S.mats.data(), n*sizeof(Mat));
  rd(&n,4); S.tris.resize(n); rd(S.tris.data(), n*sizeof(Tri));
  rd(&n,4); S.texs.resize(n);
  for (auto& t : S.texs) { rd(&t.w,4); rd(&t.h,4); std::vector<uint8_t> b(t.w*t.h*3); rd(b.data(),b.size()); std::vector<float> m(b.size()); for (size_t k=0;k<b.size();++k) m[k]=b[k]/255.f; t.mip.push_back(m); t.mw.push_back(t.w); t.mh.push_back(t.h);
    while (t.mw.back()>1 && t.mh.back()>1) { int w=t.mw.back(), h=t.mh.back(), W=w/2, H=h/2; std::vector<float> q(W*H*3); const auto& s=t.mip.back(); for (int y=0;y<H;++y) for (int x=0;x<W;++x) for (int c=0;c<3;++c) q[(y*W+x)*3+c]=0.25f*(s[(2*y*w+2*x)*3+c]+s[(2*y*w+2*x+1)*3+c]+s[((2*y+1)*w+2*x)*3+c]+s[((2*y+1)*w+2*x+1)*3+c]); t.mip.push_back(q); t.mw.push_back(W); t.mh.push_back(H);} }
}
static void sample(const Tex& t, float u, float v, float lod, float* out) {
  int L=std::clamp((int)std::lround(lod),0,(int)t.mip.size()-1); int w=t.mw[L],h=t.mh[L]; const auto& m=t.mip[L]; u-=std::floor(u); v-=std::floor(v); float x=u*w-0.5f,y=(1-v)*h-0.5f; int x0=(int)std::floor(x),y0=(int)std::floor(y); float fx=x-x0,fy=y-y0; auto id=[&](int a,int b){ a=((a%w)+w)%w; b=((b%h)+h)%h; return (b*w+a)*3; };
  for (int c=0;c<3;++c) out[c]=(1-fy)*((1-fx)*m[id(x0,y0)+c]+fx*m[id(x0+1,y0)+c])+fy*((1-fx)*m[id(x0,y0+1)+c]+fx*m[id(x0+1,y0+1)+c]);
}
/* 影子：从太阳那边看过去的深度图，和 Gazebo 的影子差不多 */
struct Shadow { bool on=false; V3 r,u,d; float x0,y0,cell; int w,h; std::vector<float> z; } SH;
static void make_shadow(float cell) {
  V3 d{S.sun[0],S.sun[1],S.sun[2]}; d=d*(1/std::sqrt(dot(d,d))); V3 up{0,0,1}; if (std::fabs(d.z)>0.99f) up={0,1,0};
  V3 r{d.y*up.z-d.z*up.y,d.z*up.x-d.x*up.z,d.x*up.y-d.y*up.x}; r=r*(1/std::sqrt(dot(r,r))); V3 u{r.y*d.z-r.z*d.y,r.z*d.x-r.x*d.z,r.x*d.y-r.y*d.x};
  float x0=1e9,x1=-1e9,y0=1e9,y1=-1e9; for (auto& t : S.tris) if (S.mats[t.mat].cast) for (auto& p : t.p) { float x=dot(p,r),y=dot(p,u); x0=std::min(x0,x); x1=std::max(x1,x); y0=std::min(y0,y); y1=std::max(y1,y); }
  if (x1<x0) return; x0-=1; y0-=1; while ((x1-x0)/cell*(y1-y0)/cell>1.2e8f) cell*=1.25f;
  SH.r=r; SH.u=u; SH.d=d; SH.x0=x0; SH.y0=y0; SH.cell=cell; SH.w=(int)((x1-x0)/cell)+4; SH.h=(int)((y1-y0)/cell)+4; SH.z.assign((size_t)SH.w*SH.h,1e9f); SH.on=true;
  for (auto& t : S.tris) { if (!S.mats[t.mat].cast) continue; float X[3],Y[3],Z[3]; for (int k=0;k<3;++k) { X[k]=(dot(t.p[k],r)-x0)/cell; Y[k]=(dot(t.p[k],u)-y0)/cell; Z[k]=dot(t.p[k],d); }
    float A=(X[1]-X[0])*(Y[2]-Y[0])-(X[2]-X[0])*(Y[1]-Y[0]); if (std::fabs(A)<1e-6f) continue; int a0=std::max(0,(int)std::floor(std::min({X[0],X[1],X[2]}))),a1=std::min(SH.w-1,(int)std::ceil(std::max({X[0],X[1],X[2]}))),b0=std::max(0,(int)std::floor(std::min({Y[0],Y[1],Y[2]}))),b1=std::min(SH.h-1,(int)std::ceil(std::max({Y[0],Y[1],Y[2]})));
    for (int y=b0;y<=b1;++y) for (int x=a0;x<=a1;++x) { float px=x+0.5f,py=y+0.5f; float w0=((X[1]-px)*(Y[2]-py)-(X[2]-px)*(Y[1]-py))/A,w1=((X[2]-px)*(Y[0]-py)-(X[0]-px)*(Y[2]-py))/A,w2=1-w0-w1; if (w0<0||w1<0||w2<0) continue; float zz=w0*Z[0]+w1*Z[1]+w2*Z[2]; float& q=SH.z[(size_t)y*SH.w+x]; q=std::min(q,zz); } }
  fprintf(stderr,"shadow %d x %d, %.3f m\n",SH.w,SH.h,SH.cell);
}
static float lit(V3 p) { if (!SH.on) return 1; float x=(dot(p,SH.r)-SH.x0)/SH.cell-0.5f,y=(dot(p,SH.u)-SH.y0)/SH.cell-0.5f,z=dot(p,SH.d)-0.12f; int x0=(int)std::floor(x),y0=(int)std::floor(y); if (x0<0||y0<0||x0+1>=SH.w||y0+1>=SH.h) return 1; float fx=x-x0,fy=y-y0; auto at=[&](int a,int b){ return SH.z[(size_t)b*SH.w+a]<z?0.f:1.f; }; return (1-fy)*((1-fx)*at(x0,y0)+fx*at(x0+1,y0))+fy*((1-fx)*at(x0,y0+1)+fx*at(x0+1,y0+1)); }
struct Cam { std::string mode, out; int w,h; float fx,fy,cx,cy,R[9]; V3 t; };
struct PV { V3 c, n; float u, v; };
static void render(const Cam& cam) {
  const bool th=cam.mode=="thermal"; const int ss=th?1:2; const int W=cam.w*ss,H=cam.h*ss; const float fx=cam.fx*ss,fy=cam.fy*ss,cx=(cam.cx)*ss,cy=(cam.cy)*ss;
  std::vector<float> z(W*H,1e9f); std::vector<float> col(W*H*(th?1:3)); for (int i=0;i<W*H;++i) { if (th) col[i]=S.amb_temp; else for (int c=0;c<3;++c) col[i*3+c]=S.sky[c]; }
  const float* R=cam.R; auto toC=[&](V3 p){ V3 d=p-cam.t; return V3{R[0]*d.x+R[3]*d.y+R[6]*d.z,R[1]*d.x+R[4]*d.y+R[7]*d.z,R[2]*d.x+R[5]*d.y+R[8]*d.z}; };
  const float nearz=0.05f; V3 sun{S.sun[0],S.sun[1],S.sun[2]}; float sl=std::sqrt(dot(sun,sun)); sun=sun*(1/sl);
  std::vector<std::pair<float,int>> order; std::vector<int> soft; for (int k=0;k<(int)S.tris.size();++k) { const Mat& m=S.mats[S.tris[k].mat]; if (m.alpha>=1.f||th) soft.push_back(k); /* Gazebo 的热像仪把半透明的也当成不透明的 */ else { const Tri& t=S.tris[k]; V3 c=toC((t.p[0]+t.p[1]+t.p[2])*(1.f/3)); V3 e1=t.p[1]-t.p[0],e2=t.p[2]-t.p[0]; V3 g{e1.y*e2.z-e1.z*e2.y,e1.z*e2.x-e1.x*e2.z,e1.x*e2.y-e1.y*e2.x}; if (dot(g,t.p[0]-cam.t)<0) order.push_back({-c.z,k}); } }
  std::sort(order.begin(),order.end()); for (auto& o : order) soft.push_back(o.second);
  for (int index : soft) { const auto& t=S.tris[index]; const float alpha=th?1.f:S.mats[t.mat].alpha;
    PV in[4], poly[8]; int n=3; for (int k=0;k<3;++k) in[k]={toC(t.p[k]),t.n[k],t.uv[2*k],t.uv[2*k+1]};
    if (in[0].c.z<nearz&&in[1].c.z<nearz&&in[2].c.z<nearz) continue;
    int m=0; for (int k=0;k<n;++k) { const PV&a=in[k],&b=in[(k+1)%n]; bool ia=a.c.z>=nearz, ib=b.c.z>=nearz; if (ia) poly[m++]=a; if (ia!=ib) { float s=(nearz-a.c.z)/(b.c.z-a.c.z); poly[m++]={a.c+(b.c-a.c)*s,a.n+(b.n-a.n)*s,a.u+(b.u-a.u)*s,a.v+(b.v-a.v)*s}; } }
    const Mat& mat=S.mats[t.mat]; if (!th && mat.shine<0) continue; /* 只有热像仪看得到的 */
    for (int q=1;q+1<m;++q) { const PV* v[3]={&poly[0],&poly[q],&poly[q+1]}; float X[3],Y[3],iz[3]; for (int k=0;k<3;++k) { iz[k]=1.f/v[k]->c.z; X[k]=fx*v[k]->c.x*iz[k]+cx; Y[k]=fy*v[k]->c.y*iz[k]+cy; }
      float A=(X[1]-X[0])*(Y[2]-Y[0])-(X[2]-X[0])*(Y[1]-Y[0]); if (std::fabs(A)<1e-6f) continue; int x0=std::max(0,(int)std::floor(std::min({X[0],X[1],X[2]}))),x1=std::min(W-1,(int)std::ceil(std::max({X[0],X[1],X[2]}))),y0=std::max(0,(int)std::floor(std::min({Y[0],Y[1],Y[2]}))),y1=std::min(H-1,(int)std::ceil(std::max({Y[0],Y[1],Y[2]}))); if (x0>x1||y0>y1) continue;
      for (int y=y0;y<=y1;++y) for (int x=x0;x<=x1;++x) { float px=x+0.5f,py=y+0.5f; float w0=((X[1]-px)*(Y[2]-py)-(X[2]-px)*(Y[1]-py))/A,w1=((X[2]-px)*(Y[0]-py)-(X[0]-px)*(Y[2]-py))/A,w2=1-w0-w1; if (w0<0||w1<0||w2<0) continue; float i=w0*iz[0]+w1*iz[1]+w2*iz[2],d=1/i; float& zb=z[y*W+x]; if (d>=zb) continue; if (alpha>=1.f) zb=d;
        if (th) { col[y*W+x]=mat.temp>0?mat.temp:S.amb_temp; continue; }
        float a0=w0*iz[0]*d,a1=w1*iz[1]*d,a2=w2*iz[2]*d; V3 nn=v[0]->n*a0+v[1]->n*a1+v[2]->n*a2; float ln=std::sqrt(dot(nn,nn)); nn=nn*(1/std::max(1e-6f,ln)); float L=std::max(0.f,-dot(nn,sun)); float base[3]={mat.rgb[0],mat.rgb[1],mat.rgb[2]};
        if (mat.tex>=0) { const Tex& tx=S.texs[mat.tex]; float u=v[0]->u*a0+v[1]->u*a1+v[2]->u*a2,vv=v[0]->v*a0+v[1]->v*a1+v[2]->v*a2; float wa=std::fabs((v[1]->u-v[0]->u)*(v[2]->v-v[0]->v)-(v[2]->u-v[0]->u)*(v[1]->v-v[0]->v))*tx.w*tx.h; V3 e1=v[1]->c-v[0]->c,e2=v[2]->c-v[0]->c; V3 cr{e1.y*e2.z-e1.z*e2.y,e1.z*e2.x-e1.x*e2.z,e1.x*e2.y-e1.y*e2.x}; float ga=std::sqrt(dot(cr,cr)); float tpm=std::sqrt(wa/std::max(1e-9f,ga)); float lod=std::log2(std::max(1.f,tpm*d/fx)); float s[3]; sample(tx,u,vv,lod,s); for (int c=0;c<3;++c) base[c]*=s[c]; }
        float sp=0; V3 pc{(px-cx)/fx*d,(py-cy)/fy*d,d}; V3 pw={R[0]*pc.x+R[1]*pc.y+R[2]*pc.z,R[3]*pc.x+R[4]*pc.y+R[5]*pc.z,R[6]*pc.x+R[7]*pc.y+R[8]*pc.z}; if (SH.on && L>0) L*=lit(pw+cam.t); if (mat.shine>0) { float lp=std::sqrt(dot(pw,pw)); V3 h=(pw*(-1/lp))-sun; float lh=std::sqrt(dot(h,h)); sp=mat.shine*0.5f*std::pow(std::max(0.f,dot(nn,h)/std::max(1e-6f,lh)),30.f); }
        for (int c=0;c<3;++c) { float q=std::min(1.f,base[c]*(S.ambient+0.75f*L)+sp); float& o=col[(y*W+x)*3+c]; o=o+(q-o)*alpha; } } } }
  FILE* f=fopen(cam.out.c_str(),"wb"); if (!f) return;
  if (th) { fprintf(f,"P5\n%d %d\n65535\n",W,H); std::vector<uint8_t> b(W*H*2); for (int i=0;i<W*H;++i) { const float q=655.35f/255; int v=std::clamp((int)std::lround(std::lround(col[i]/q)*q*100),0,65535); /* Gazebo 的热像仪内部只有 8 位 */ b[2*i]=v>>8; b[2*i+1]=v&255; } fwrite(b.data(),1,b.size(),f); }
  else { fprintf(f,"P6\n%d %d\n255\n",cam.w,cam.h); std::vector<uint8_t> b(cam.w*cam.h*3); for (int y=0;y<cam.h;++y) for (int x=0;x<cam.w;++x) for (int c=0;c<3;++c) { float s=0; for (int a=0;a<ss;++a) for (int q=0;q<ss;++q) s+=col[((y*ss+a)*W+x*ss+q)*3+c]; b[(y*cam.w+x)*3+c]=(uint8_t)std::lround(255*std::min(1.f,s/(ss*ss))); } fwrite(b.data(),1,b.size(),f); }
  fclose(f);
}
static bool parse(const std::string& line, Cam& c) { std::istringstream s(line); s>>c.mode>>c.w>>c.h>>c.fx>>c.fy>>c.cx>>c.cy; for (float& v : c.R) s>>v; s>>c.t.x>>c.t.y>>c.t.z>>c.out; return !c.out.empty(); }
int main(int argc,char** argv) { load(argv[1]); if (const char* e=getenv("RAST_SHADOW")) if (atof(e)>0) make_shadow(atof(e)); std::ifstream f(argc>2?argv[2]:"/dev/stdin"); std::vector<Cam> cams; std::string line; bool any=false; while (std::getline(f,line)) { if (line=="GO") {
#pragma omp parallel for schedule(dynamic)
  for (size_t i=0;i<cams.size();++i) render(cams[i]);
  cams.clear(); any=true; printf("OK\n"); fflush(stdout); continue; } Cam c; if (parse(line,c)) cams.push_back(c); }
#pragma omp parallel for schedule(dynamic)
  for (size_t i=0;i<cams.size();++i) render(cams[i]);
  (void)any; return 0; }
