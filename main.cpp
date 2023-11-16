#include <GL/glew.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"
#include <stdio.h>
#include <UI/orbitball.h>
#include "ImGuiFileBrowser.h"
#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION
#endif
#include <GLFW/glfw3.h>
#include "IO/io_obj.h"
#include <point3.h>
#include <box3.h>
#include <GL_functions/GLDrawMesh.h>
#include <GL_functions/GLPick.h>
//#include "developable/developable_contraints.h"
#include "developable/developable_approximation.h"
#include <solve/linear_constraint.h>
#include <IO/path_functions.h>
#include <color_functions.h>
//#include <point_match.h>
#include <best_rotation.h>
#include <mesh_functions.h>
#include "developable/developable_statistics.h"

#include <GL_functions/GLDrawField.h>
#include <smooth_cross_field.h>
#include <mesh_sampling.h>
#include <smooth_mesh.h>
#include <color_functions.h>
#include <quadrangulation.h>
#include <UV_multi_patch_param.h>
typedef double ScalarType;

GLFWwindow* window;
std::string PathTargetMesh;
std::string PathMotorcycle;
//std::string PathRestMesh;
UI::OrbitBall trackball,trackballUV;
imgui_addons::ImGuiFileBrowser file_dialog;
//std::ostringstream oss;
ImVec4 clear_color = ImVec4(1.0f, 1.0f, 1.0f, 1.00f);

Geo::Point3<ScalarType> target_mesh_color(0.79, 0.9, 0.87);
Geo::Point3<ScalarType> solved_mesh_color(0.9,0.79, 0.87);

//ImVec4 mesh_color = ImVec4(0.79f, 0.9f, 0.87f, 1.00f);
float line_thick=1.f;
int selected_rend_item = 5;

// [Win32] Our example includes a copy of glfw3.lib pre-compiled with VS2010 to maximize ease of testing and compatibility with old VS compilers.
// To link with VS2010-era libraries, VS2015+ requires linking with legacy_stdio_definitions.lib, which we do using this pragma.
// Your own project should not be affected, as you are likely to link with a newer binary of GLFW that is adequate for your version of Visual Studio.
#if defined(_MSC_VER) && (_MSC_VER >= 1900) && !defined(IMGUI_DISABLE_WIN32_FUNCTIONS)
#pragma comment(lib, "legacy_stdio_definitions")
#endif

//the target position of the mesh
std::vector<Geo::Point3<ScalarType > > TargetVertPos;
//solved vertices positions
std::vector<Geo::Point3<ScalarType > > SolvedVertPos;
//solved UV positions
std::vector<Geo::Point2<ScalarType> > SolvedVertPosUV;

//connectivity
std::vector<std::vector<int> > ConnectivityMesh;
//face normal target
std::vector<Geo::Point3<ScalarType> > TargetFaceNormals;
std::vector<Geo::Point3<ScalarType> > TargetVertNormal;

//face normal solved
std::vector<Geo::Point3<ScalarType> > SolvedFaceNormals;
std::vector<Geo::Point3<ScalarType> > SolvedVertNormal;

//QUAD SAMPLED MESH
//the target position of the mesh
std::vector<Geo::Point3<ScalarType > > TargetVertPosQuad;
//solved vertices positions
std::vector<Geo::Point3<ScalarType > > SolvedVertPosQuad;
//solved UV positions
std::vector<Geo::Point2<ScalarType> > SolvedVertPosUVQuad;
//connectivity
std::vector<std::vector<int> > ConnectivityMeshQuad;
//face normal target
std::vector<Geo::Point3<ScalarType> > TargetFaceNormalsQuad;
std::vector<Geo::Point3<ScalarType> > TargetVertNormalQuad;
//face normal solved
std::vector<Geo::Point3<ScalarType> > SolvedFaceNormalsQuad;
std::vector<Geo::Point3<ScalarType> > SolvedVertNormalQuad;
//END SAMPLED MESH


//the bounding boxes for visualization
Geo::Box3<ScalarType> TargetMeshBox;
Geo::Box3<ScalarType> SolvedMeshBox;
Geo::Box2<ScalarType> SolvedMeshBoxUV;


std::vector<std::vector<int> > CComponents;
std::vector<std::vector<int> > CComponentsQuad;

bool DrawRestShape=false;
bool DrawSolvedMesh=true;
bool DrawTargetMesh=true;
bool DrawCrossField=true;
bool DrawWire=true;
bool DrawCross=true;
bool DrawConstraints=true;
bool DrawQuadMesh=false;

std::vector<int> CurrenUVDirItem;
int CurrWSel=1;
int CurrMetSel=1;
int currentColorItem=0;
int oldColorItem=currentColorItem;

std::vector<Geo::Point3<ScalarType> > FaceColorTarget;
std::vector<Geo::Point3<ScalarType> > FaceColorSolved;

std::vector<Geo::Point3<ScalarType> > FaceColorQuad;

ScalarType MaxVal=0;
ScalarType AvgVal=0;

//per vertex curvature Field
std::vector<Field::CrossF<ScalarType> > VertCurv;
std::vector<Field::CrossF<ScalarType> > FaceCurv;

//bool has_motorcycle=false;
bool has_split_patch=false;
bool has_cross_field=false;
bool has_triangle_mesh=false;
bool HasUVMapping=false;
bool HasQuadMesh=false;
bool HasDevInitialized=false;

int CurrKernelVisualCross=1;
int OldCurrKernelVisualCross=CurrKernelVisualCross;

//std::vector<Field::CrossF<ScalarType> > VertCurvVisual;
std::vector<Field::CrossF<ScalarType> > FaceCurvVisual;


std::vector<std::pair<int,int> > MotorcycleEdges;
int CurrPatch=0;

//the developable approximation
DevelopableApproximation<ScalarType> DevApprox(TargetVertPosQuad,SolvedVertPosQuad,ConnectivityMeshQuad,SolvedVertPosUVQuad);
DevelopableStatistics<ScalarType> DevStats(DevApprox);


void UpdateColorByCC()
{
    FaceColorTarget=std::vector<Geo::Point3<ScalarType> >(ConnectivityMesh.size(),target_mesh_color);
    FaceColorSolved=std::vector<Geo::Point3<ScalarType> >(ConnectivityMesh.size(),solved_mesh_color);

    if (CComponents.size()>=2)
    {
        for (size_t i=0;i<CComponents.size();i++)
        {
            Geo::Point3<ScalarType> ColPart=Geo::ScatterColor<ScalarType>(CComponents.size(),i);
            for (size_t j=0;j<CComponents[i].size();j++)
            {
                int IndexF=CComponents[i][j];
                FaceColorTarget[IndexF]=ColPart;
                FaceColorSolved[IndexF]=ColPart;
            }
        }
    }

    FaceColorQuad=std::vector<Geo::Point3<ScalarType> >(ConnectivityMeshQuad.size(),solved_mesh_color);

    if (CComponents.size()>=2)
    {
        for (size_t i=0;i<CComponentsQuad.size();i++)
        {
            Geo::Point3<ScalarType> ColPart=Geo::ScatterColor<ScalarType>(CComponentsQuad.size(),i);
            for (size_t j=0;j<CComponentsQuad[i].size();j++)
            {
                int IndexF=CComponentsQuad[i][j];
                FaceColorQuad[IndexF]=ColPart;
            }
        }
    }
}

void UpdateNormalMesh()
{
    Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,
                        SolvedFaceNormals,SolvedVertNormal);

    Geo::ComputeNormals(TargetVertPos,ConnectivityMesh,
                        TargetFaceNormals,TargetVertNormal);
}

void UpdateNormalMeshQuad()
{
    Geo::ComputeNormals(SolvedVertPosQuad,ConnectivityMeshQuad,
                        SolvedFaceNormalsQuad,SolvedVertNormalQuad);

    Geo::ComputeNormals(TargetVertPosQuad,ConnectivityMeshQuad,
                        TargetFaceNormalsQuad,TargetVertNormalQuad);
}

//subsample cross field for visualization
void UpdateVisualCross()
{
    if (CurrKernelVisualCross==0)
    {
        //VertCurvVisual=VertCurv;
        FaceCurvVisual=FaceCurv;
        return;
    }
    //    std::vector<int> Selected;
    //    Geo::MeshSampling<ScalarType>::SampleVert(ConnectivityTris,TargetVertPos.size(),
    //                                              CurrKernelVisualCross,Selected);
    //    VertCurvVisual.clear();
    //    for (size_t i=0;i<Selected.size();i++)
    //    {
    //        int IndexV=Selected[i];
    //        VertCurvVisual.push_back(VertCurv[IndexV]);
    //    }
    std::vector<int> Selected;
    Geo::MeshSampling<ScalarType>::SampleFaces(ConnectivityMesh,CurrKernelVisualCross,Selected);
    FaceCurvVisual.clear();
    for (size_t i=0;i<Selected.size();i++)
    {
        int IndexV=Selected[i];
        FaceCurvVisual.push_back(FaceCurv[IndexV]);
    }
}

void UpdateColorMesh()
{

    switch(currentColorItem)
    {
    case 0://Uniform
        UpdateColorByCC();
        break;
    case 1://Angle Distortion
        //DevStats.GetFaceSolvedColorByUVDistortion(TriFaceColorSolved,Geo::UVDistortion<ScalarType>::AngleDist);
        //UpdateQuadColorFromTris();
        break;
    case 2://Area Distortion
        //DevStats.GetFaceSolvedColorByUVDistortion(TriFaceColorSolved,Geo::UVDistortion<ScalarType>::AreaDist);
        //UpdateQuadColorFromTris();
        break;
    case 3://Edge Distortion
        //DevStats.GetFaceSolvedColorByUVDistortion(TriFaceColorSolved,Geo::UVDistortion<ScalarType>::EdgeDist);
        //UpdateQuadColorFromTris();
        break;
    case 4://Scaled Jacobian
        //DevStats.GetFaceSolvedColorByUVDistortion(TriFaceColorSolved,Geo::UVDistortion<ScalarType>::ScaledJacobianDist);
        //UpdateQuadColorFromTris();
        break;
    case 5://DistanceError
        //DevStats.GetFaceColorByDistance(TriFaceColorSolved);
        //UpdateQuadColorFromTris();
        break;
    default:
        assert(0);
    }
}


ScalarType minQCrossVert,maxQCrossVert;
void InitCrossField()
{
    int Nring=4;
    ComputeCurvatureField<ScalarType>(TargetVertPos,ConnectivityMesh,
                                      TargetFaceNormals,TargetVertNormal,
                                      VertCurv,FaceCurv,Nring);

    Field::CrossF<ScalarType>::getMinMaxQ(VertCurv,minQCrossVert,maxQCrossVert);
    has_cross_field=true;
    UpdateVisualCross();
}

void ParametrizePatches()
{
    HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(SolvedVertPos,ConnectivityMesh,SolvedVertPosUV);
    //HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::Arap(SolvedVertPos,ConnectivityMesh,SolvedVertPosUV);
    SolvedMeshBoxUV.Init(SolvedVertPosUV);
}

void Quadrangulate()
{
    Geo::Quadrangulation<ScalarType>::MultiComponentQuadrangulateRaster(SolvedVertPosUV,SolvedVertPos,ConnectivityMesh,
                                                                        SolvedVertPosUVQuad,SolvedVertPosQuad,ConnectivityMeshQuad);
    TargetVertPosQuad=SolvedVertPosQuad;
    UpdateNormalMeshQuad();
    HasQuadMesh=true;

    std::vector<std::vector<int> > NextFQ,NextEQ;
    Geo::getFFAdjacency(ConnectivityMeshQuad, NextFQ,NextEQ);
    FFConnectedComponenent(ConnectivityMeshQuad,NextFQ,NextEQ,CComponentsQuad);
    UpdateColorMesh();
}

void OptimizeStep()
{
   DevApprox.OptimizationStep(false,false);
}

//void TestQuadrangulate()
//{
//    std::vector<Geo::Point2<ScalarType> > quad_vert2D;
//    std::vector<Geo::Point3<ScalarType> > quad_vert3D;
//    std::vector<std::vector<int> > quadF;

////    Geo::Quadrangulation<ScalarType>::QuadrangulateRaster(SolvedVertPosUV,SolvedVertPos,ConnectivityTris,
////                                                          quad_vert2D,quad_vert3D,quadF);


////   Geo::Quadrangulation<ScalarType>:: MultiComponentQuadrangulateRaster(SolvedVertPosUV,SolvedVertPos,ConnectivityTris,quad_vert2D,quad_vert3D,quadF);
////   bool Saved=WriteOBJ<ScalarType>(std::string("./quad_test.obj"),quad_vert3D,quadF);
//}

void UpdateDevStrategy()
{

    //    switch(CurrenUVDirItem[CurrPatch])
    //    {
    //    case 0:
    //        DevApprox.PerCompDDMode[CurrPatch]=DevelopableApproximation<ScalarType>::DevDirNone;
    //        break;
    //    case 1:
    //        DevApprox.PerCompDDMode[CurrPatch]=DevelopableApproximation<ScalarType>::DevDirU;
    //        break;
    //    case 2:
    //        DevApprox.PerCompDDMode[CurrPatch]=DevelopableApproximation<ScalarType>::DevDirV;
    //        break;
    //        /*
    //    case 3:
    //        DevApprox.DDMode=DevelopableApproximation<ScalarType>::DevDirBest;
    //        break;*/
    //    default: assert(0);
    //    }
}

void UpdateVisStrategy()
{
    //    for (size_t i=0;i<DevApprox.PerCompDDMode.size();i++)
    //    {
    //        if (DevApprox.PerCompDDMode[i]==DevelopableApproximation<ScalarType>::DevDirNone)
    //            CurrenUVDirItem[i]=0;
    //        if (DevApprox.PerCompDDMode[i]==DevelopableApproximation<ScalarType>::DevDirU)
    //            CurrenUVDirItem[i]=1;
    //        if (DevApprox.PerCompDDMode[i]==DevelopableApproximation<ScalarType>::DevDirV)
    //            CurrenUVDirItem[i]=2;
    //    }
}



void UpdateSolveStrategy()
{
    //    switch(CurrMetSel)
    //    {

    //    case 0:
    //        DevApprox.SType=DevelopableApproximation<ScalarType>::STLaplacian;
    //        break;
    //    case 1:
    //        DevApprox.SType=DevelopableApproximation<ScalarType>::STNearest;
    //        break;
    //    default: assert(0);
    //        // code block
    //    }
}

void UpdateWStrategy()
{
    //    switch(CurrWSel)
    //    {
    //    case 0:
    //        DevApprox.WTMode=DevelopableApproximation<ScalarType>::WTUniform;
    //        break;
    //    case 1:
    //        DevApprox.WTMode=DevelopableApproximation<ScalarType>::WTCotangentTarget;
    //        break;
    //    default: assert(0);
    //        // code block
    //    }
}

//void UpdateQuadColorFromTris()
//{

//    QuadFaceColorTarget.resize(ConnectivityQuad.size(),target_mesh_color);
//    QuadFaceColorSolved.resize(ConnectivityQuad.size(),solved_mesh_color);
//    for (size_t i=0;i<QuadFaceColorTarget.size();i++)
//    {
//        int IndexTriF0=i*2;
//        int IndexTriF1=IndexTriF0+1;
//        QuadFaceColorTarget[i]=(TriFaceColorTarget[IndexTriF0]+TriFaceColorTarget[IndexTriF1])/(ScalarType)2;
//        QuadFaceColorSolved[i]=(TriFaceColorSolved[IndexTriF0]+TriFaceColorSolved[IndexTriF1])/(ScalarType)2;
//    }
//}

//void UpdateColorByCC()
//{
//    QuadFaceColorTarget=std::vector<Geo::Point3<ScalarType> >(ConnectivityQuad.size(),target_mesh_color);
//    QuadFaceColorSolved=std::vector<Geo::Point3<ScalarType> >(ConnectivityQuad.size(),solved_mesh_color);
//    if (CComponents.size()<2)
//        return;

//    for (size_t i=0;i<CComponents.size();i++)
//    {
//        Geo::Point3<ScalarType> ColPart=Geo::ScatterColor<ScalarType>(CComponents.size(),i);
//        for (size_t j=0;j<CComponents[i].size();j++)
//        {
//            int IndexF=CComponents[i][j];
//            QuadFaceColorTarget[IndexF]=(QuadFaceColorTarget[IndexF]+ColPart)/(ScalarType)2;
//            QuadFaceColorSolved[IndexF]=(QuadFaceColorSolved[IndexF]+ColPart)/(ScalarType)2;
//        }
//    }
//}



//void SplitByPaths()
//{
//    std::cout<<"Splitting in connected Components"<<std::endl;
//    std::vector<std::vector<int> > NextF,NextE;
//    Geo::getFFAdjacency(ConnectivityQuad, NextF,NextE);
//    SplitMeshFromEdges<ScalarType>(SolvedVertPos,ConnectivityQuad,NextF,NextE,MotorcycleEdges);
//    TargetVertPos=SolvedVertPos;

//    Geo::ComputeNormals(SolvedVertPos,ConnectivityQuad,
//                        QuadSolvedFaceNormals,SolvedVertNormal);

//    QuadTargetFaceNormals=QuadSolvedFaceNormals;
//    TargetVertNormal=SolvedVertNormal;


//    Geo::getFFAdjacency(ConnectivityQuad, NextF,NextE);
//    FFConnectedComponenent(ConnectivityQuad,NextF,NextE,CComponents);

//    has_split=true;
//    UpdateColorMesh();
//}


void SplitByPaths()
{
    std::cout<<"Splitting in connected Components"<<std::endl;
    std::vector<std::vector<int> > NextF,NextE;
    Geo::getFFAdjacency(ConnectivityMesh, NextF,NextE);
    SplitMeshFromEdges<ScalarType>(SolvedVertPos,ConnectivityMesh,NextF,NextE,MotorcycleEdges);
    TargetVertPos=SolvedVertPos;

    UpdateNormalMesh();

    Geo::getFFAdjacency(ConnectivityMesh, NextF,NextE);
    FFConnectedComponenent(ConnectivityMesh,NextF,NextE,CComponents);

    has_split_patch=true;
    UpdateColorMesh();
}

bool LoadMotorcycle_edges(bool writeInfo=true)
{
    if (writeInfo)
        std::cout<<"Loading:"<<PathMotorcycle.c_str()<<std::endl;
    std::ifstream fin(PathMotorcycle.c_str());
    if(!fin) return false;

    std::string str;

    MotorcycleEdges.clear();

    while (!fin.eof())
    {
        std::string str;
        fin>>str;
        if (str==std::string("e"))
        {
            int V0,V1;
            fin>>V0;
            fin>>V1;
            V0--;
            V1--;
            std::pair<int,int> Entry(std::min(V0,V1),std::max(V0,V1));
            MotorcycleEdges.push_back(Entry);
        }
    }
    if (writeInfo)
    {
        std::cout<<"Read:"<<MotorcycleEdges.size()<<" motorcycle edges"<<std::endl;
    }
    fin.close();
    return true;
}

//void InitTriangleMeshFormQuad()
//{
//    //split the quad into tris
//    std::cout<<"Splitting into Tris "<<std::endl;
//    SplitQuadIntoTris(TargetVertPos,ConnectivityQuad,ConnectivityTris);

//    std::cout<<"Computing Normals for TriMesh"<<std::endl;
//    //compute normals on the triangle mesh
//    Geo::ComputeNormals(TargetVertPos,ConnectivityTris,
//                        TriTargetFaceNormals,TargetVertNormal);

//    //then the solved are the same initially
//    TriSolvedFaceNormals=TriTargetFaceNormals;
//    SolvedVertNormal=TargetVertNormal;

//    TriFaceColorTarget=std::vector<Geo::Point3<ScalarType> > (ConnectivityTris.size(),target_mesh_color);
//    TriFaceColorSolved=std::vector<Geo::Point3<ScalarType> > (ConnectivityTris.size(),solved_mesh_color);
//    has_trianle_mesh=true;
//}

void InitTriangleMeshFormQuad()
{
    bool isQuad=IsAllQuad(ConnectivityMesh);
    bool isTris=IsAllTris(ConnectivityMesh);

    if (isTris)return;
    assert(isQuad);

    //split the quad into tris
    std::cout<<"Splitting into Tris "<<std::endl;
    std::vector<std::vector<int> > FaceTris;
    SplitQuadIntoTris(TargetVertPos,ConnectivityMesh,FaceTris);
    ConnectivityMesh=FaceTris;
    UpdateNormalMesh();
    UpdateColorMesh();
    has_triangle_mesh=true;
}

void LoadMesh()
{
    std::cout<<"Loading "<<PathTargetMesh.c_str()<<std::endl;
    std::vector<std::vector<int> > ConnectivityTarget;
    std::vector<std::vector<int> > ConnectivityRest;
    bool loadedTargMesh=LoadOBJ(PathTargetMesh,TargetVertPos,ConnectivityMesh,true);
    if (!loadedTargMesh)
    {
        std::cout<<"ERROR:Target Mesh not loaded"<<std::endl;
        exit(0);
    }

    bool isQuad=IsAllQuad(ConnectivityMesh);
    bool isTris=IsAllTris(ConnectivityMesh);
    if (!(isQuad || isTris))
    {
        std::cout<<"ERROR:input mesh shold be quad or tris"<<std::endl;
        exit(0);
    }

    if (isTris)
        has_triangle_mesh=true;
    else
        has_triangle_mesh=false;

    SolvedVertPos=TargetVertPos;

    TargetMeshBox.Init(TargetVertPos);
    SolvedMeshBox=TargetMeshBox;

    UpdateNormalMesh();
}

//void LoadMesh()
//{
//    std::cout<<"Loading "<<PathTargetMesh.c_str()<<std::endl;
//    std::vector<std::vector<int> > ConnectivityTarget;
//    std::vector<std::vector<int> > ConnectivityRest;
//    bool loadedTargMesh=LoadOBJ(PathTargetMesh,TargetVertPos,ConnectivityQuad,true);
//    if (!loadedTargMesh)
//    {
//        std::cout<<"ERROR:Target Mesh not loaded"<<std::endl;
//        exit(0);
//    }
//    SolvedVertPos=TargetVertPos;

//    TargetMeshBox.Init(TargetVertPos);
//    SolvedMeshBox=TargetMeshBox;

//    Geo::ComputeNormals(TargetVertPos,ConnectivityQuad,
//                        QuadTargetFaceNormals,TargetVertNormal);
//    QuadSolvedFaceNormals=QuadTargetFaceNormals;
//    SolvedVertNormal=TargetVertNormal;


//    enum MType{MT_Triangle,MT_Tetra,MT_Other};

//    InputMeshType= MeshType(ConnectivityQuad);
//}

void UpdateAvgMax()
{
    //    switch(currentColorItem)
    //    {
    //    case 0://Uniform
    //        break;
    //    case 1://Angle Distortion
    //        DevStats.GetStatsSolvedUVDistortion(Geo::UVDistortion<ScalarType>::AngleDist,MaxVal,AvgVal,true);
    //        break;
    //    case 2://Area Distortion
    //        DevStats.GetStatsSolvedUVDistortion(Geo::UVDistortion<ScalarType>::AreaDist,MaxVal,AvgVal,true);
    //        break;
    //    case 3://Edge Distortion
    //        DevStats.GetStatsSolvedUVDistortion(Geo::UVDistortion<ScalarType>::EdgeDist,MaxVal,AvgVal,true);
    //        break;
    //    case 4://Scaled Jacobian
    //        DevStats.GetStatsSolvedUVDistortion(Geo::UVDistortion<ScalarType>::ScaledJacobianDist,MaxVal,AvgVal,true);
    //        break;
    //        //    case 5://LaplacianError
    //        //        DevStats.GetStatsVertLaplacianError(MaxVal,AvgVal,true);
    //        //        break;
    //    case 5://DistanceError
    //        DevStats.GetStatsVertDistance(MaxVal,AvgVal,true);
    //        break;
    //    default:
    //        assert(0);
    //    }
    //    std::cout<<"Max:"<<MaxVal<<" Avg:"<<AvgVal<<std::endl;
}

static void glfw_error_callback(int error, const char* description)
{
    fprintf(stderr, "Glfw Error %d: %s\n", error, description);
}

static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos)
{
    if(ImGui::GetIO().WantCaptureMouse) return;


    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    float xscale, yscale;
    glfwGetWindowContentScale(window, &xscale, &yscale);
    xpos*=xscale;
    ypos*=yscale;
    ypos=(display_h)-ypos;

    if (!DrawRestShape)
        trackball.MouseMove((int)xpos,(int)ypos);
    else
        trackballUV.MouseMove((int)xpos,(int)ypos);
}

void mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{
    (void) mods;

    if(ImGui::GetIO().WantCaptureMouse) return;

    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    float xscale, yscale;
    glfwGetWindowContentScale(window, &xscale, &yscale);
    double xpos, ypos;
    glfwGetCursorPos(window, &xpos, &ypos);
    xpos*=xscale;
    ypos*=yscale;
    ypos=(display_h)-ypos;

    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
    {
        if (!DrawRestShape)
            trackball.MouseDown((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);
        else
        {
            trackballUV.ButtonDown(UI::OrbitBall::KEY_CTRL);
            trackballUV.MouseDown((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);
        }
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
    {
        if (!DrawRestShape)
            trackball.MouseUp((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);
        else
        {
            trackballUV.ButtonUp(UI::OrbitBall::KEY_CTRL);
            trackballUV.MouseUp((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);
        }
    }

}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    (void)window;
    (void)xoffset;

    if (!DrawRestShape)
        trackball.MouseWheel(yoffset);
    else
        trackballUV.MouseWheel(yoffset);
}

void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    (void)window;
    (void)scancode;
    (void)mods;

    if (key == GLFW_KEY_LEFT_CONTROL && action == GLFW_PRESS)
        trackball.ButtonDown(UI::OrbitBall::KEY_CTRL);

    if (key == GLFW_KEY_LEFT_CONTROL && action == GLFW_RELEASE)
        trackball.ButtonUp(UI::OrbitBall::KEY_CTRL);
}

void InitGLFW_Window()
{
    if (!glfwInit())
    {
        //std::cout<<"Error Initializing GLFW"<<std::endl;
        exit(0);
    }
    //return 1;

    window = glfwCreateWindow(1280, 720, "Dear ImGui GLFW+OpenGL2 example", NULL, NULL);
    // if (window == NULL)
    //     return 1;
    if (window == NULL)
    {
        //std::cout<<"Error Initializing GLFW Window"<<std::endl;
        exit(0);
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    // Setup window
    glfwSetErrorCallback(glfw_error_callback);
    glfwSetCursorPosCallback(window, cursor_position_callback);
    glfwSetMouseButtonCallback(window, mouse_button_callback);
    glfwSetScrollCallback(window, scroll_callback);
    glfwSetKeyCallback(window, key_callback);
}

void InitIMGui()
{
    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    //io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls

    // Setup Dear ImGui style
    ImGui::StyleColorsClassic();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL2_Init();
}


void SetRenderBar()
{
    ImGui::Begin("Developable Approximation",NULL,ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1, 0, 1, 1), "DRAW");

    //if (HasQuadMesh)
    ImGui::Checkbox("DrawQuadMesh", &DrawQuadMesh);
    if (!HasQuadMesh)DrawQuadMesh=false;
    //if (HasUVMapping)
    ImGui::Checkbox("RestShape", &DrawRestShape);
    if (!HasUVMapping)DrawRestShape=false;

    ImGui::Checkbox("Target Mesh", &DrawTargetMesh);
    ImGui::Checkbox("Solved Mesh", &DrawSolvedMesh);
    ImGui::Checkbox("Draw Contraints", &DrawConstraints);

    //if (DrawTargetMesh || DrawSolvedMesh)
    //    ImGui::Checkbox("Draw Wire", &DrawWire);


    ImGui::Checkbox("Show Field", &DrawCrossField);
    if (!has_cross_field)DrawCrossField=false;
            //        if (DrawCrossField)
            //        {
            ImGui::SliderInt("Integer Slider Label", &CurrKernelVisualCross, 0, 2);
    if ((DrawCrossField)&&(CurrKernelVisualCross!=OldCurrKernelVisualCross))
    {
        OldCurrKernelVisualCross=CurrKernelVisualCross;
        UpdateVisualCross();
    }
    //        }
    //    }

//    if (!has_triangle_mesh)
//    {
      if (ImGui::Button("Split Into Triangles"))
      {
          if (!has_triangle_mesh)
            InitTriangleMeshFormQuad();
      }
//        ImGui::End();
//        return;
//    }


    //if has motorcycle edges
//    if (!has_split_patch)
//    {
        if (ImGui::Button("Split By Motorcycle"))
        {
            if (!has_split_patch)
                    SplitByPaths();
        }

    if (ImGui::Button("InitField"))
    {
        if (has_triangle_mesh && has_split_patch)
        {
            InitCrossField();
            DrawCrossField=true;
        }
    }

    //    if (!HasUVMapping)
    //    {
    if (ImGui::Button("ParametrizePatches"))
    {
        if (has_triangle_mesh && has_split_patch)
        {
            ParametrizePatches();
            DrawCrossField=false;
            DrawRestShape=true;
        }
    }

//    //    }
//    if (!HasUVMapping)
//    {
//        ImGui::End();
//        return;
//    }

    if (ImGui::Button("QuadrangulatePatches"))
    {
        if (HasUVMapping)
        {
            Quadrangulate();
            DrawRestShape=false;
            DrawQuadMesh=true;
            DrawTargetMesh=false;
            DrawSolvedMesh=false;
        }
    }

    if (ImGui::Button("InitDevApprox"))
    {
        if (HasQuadMesh)
        {
            DevApprox.Init();
            HasDevInitialized=true;
        }
    }

    if (ImGui::Button("Find Best Dir"))
    {
        if (HasDevInitialized)
        {
            DevApprox.InitBestDevelopableDirection();
        }
    }

    if (ImGui::Button("Optimize"))
    {
        if (HasDevInitialized)
            OptimizeStep();
    }


    //    if (has_cross_field)
    //    if (ImGui::Button("Find Best Bend Directions"))
    //    {
    //        DevApprox.InitBestDevelopableDirection(VertCurv);
    //        UpdateVisStrategy();
    //    }

    //    ImGui::Separator();
    //    ImGui::TextColored(ImVec4(1, 0, 1, 1), "APPROXIMATION");

    //    ImGui::SetNextItemWidth(150.0f);

    //    if (DevApprox.NumComponents>0)
    //    {
    //        ImGui::InputInt("Integer Value", &CurrPatch, 1, 1, ImGuiInputTextFlags_CharsDecimal);
    //        CurrPatch=std::max(CurrPatch,0);
    //        CurrPatch=std::min(CurrPatch,DevApprox.NumComponents-1);
    //        static const char* items[] = { "No Direction","Direction U", "Direction V" };
    //        ImGui::Combo("Develop Dir", &CurrenUVDirItem[CurrPatch], items, IM_ARRAYSIZE(items));
    //    }

    //    UpdateDevStrategy();


    //    static const char* itemsMet[] = { "Laplacian", "Closest" };
    //    ImGui::Combo("SolveMode Mode", &CurrMetSel, itemsMet, IM_ARRAYSIZE(itemsMet));
    //    UpdateSolveStrategy();

    //    if (DevApprox.SType==DevelopableApproximation<ScalarType>::STLaplacian)
    //    {
    //        static const char* itemsCot[] = { "Uniform", "Cotangent Target" };
    //        ImGui::Combo("Cotangent Mode", &CurrWSel, itemsCot, IM_ARRAYSIZE(itemsCot));
    //        ImGui::Checkbox("Rotatin Correction", &DevApprox.RotationCorrection);
    //        UpdateWStrategy();
    //    }

    //    ImGui::Separator();
    //    ImGui::TextColored(ImVec4(1, 0, 1, 1), "DISTORTION");
    //    ImGui::SetNextItemWidth(150.0f);
    //    static const char* itemsCol[] = { "Uniform",
    //                                      "Angle Distortion",
    //                                      "Area Distortion",
    //                                      "Edge Distortion",
    //                                      "Scaled Jacobian",
    //                                      "DistanceError"};

    //    ImGui::Combo("Color", &currentColorItem, itemsCol, IM_ARRAYSIZE(itemsCol));


    //    if (currentColorItem!=oldColorItem)
    //    {
    //        UpdateColorMesh();
    //        oldColorItem=currentColorItem;
    //        UpdateAvgMax();
    //    }

    //    if (ImGui::Button("Optimize"))
    //    {
    //        DevApprox.OptimizationStep();
    //        UpdateColorMesh();
    //        UpdateAvgMax();
    //        SolvedMeshBoxUV.Init(SolvedVertPosUV);
    //        HasUVMapping=true;
    //    }

    //    if (ImGui::Button("TestQuad"))
    //    {
    //        TestQuadrangulate();
    //    }


    ////    if (ImGui::Button("Test Smooth")) {
    ////        SmoothTest();
    ////    }

    //    if (currentColorItem!=0)
    //    {
    //        ImGui::Text("Average Value: %3.3f Perc",AvgVal*100);
    //        ImGui::Text("Maximum Value: %3.3f Perc",MaxVal*100);
    //    }

    ImGui::End();

}


//void GLDrawMesh()
//{
//    int display_w, display_h;
//    glfwGetFramebufferSize(window, &display_w, &display_h);
//    glViewport(0, 0, display_w, display_h);
//    glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
//    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

//    glEnable(GL_LIGHTING);
//    glEnable(GL_LIGHT0);

//    glEnable(GL_NORMALIZE);
//    glEnable(GL_COLOR_MATERIAL);
//    glEnable(GL_CULL_FACE);
//    glEnable(GL_DEPTH_TEST);

//    glMatrixMode(GL_PROJECTION);
//    glLoadIdentity();

//    gluPerspective(40, (GLdouble)display_w/(GLdouble)display_h, 0.1, 100);
//    glMatrixMode(GL_MODELVIEW);
//    glLoadIdentity();
//    gluLookAt(0,0,3.5f,   0,0,0,   0,1,0);

//    if (!DrawRestShape)
//    {
//        trackball.GetView();
//        trackball.Apply();
//        //if (showTrackBall)
//        //trackball.DrawPostApply();
//    }
//    else
//    {
//        trackballUV.GetView();
//        trackballUV.Apply();
//    }

//    glDisable(GL_CULL_FACE);
//    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
//    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

//    if (!DrawRestShape)
//    {
//        GLDraw::glScale(3/TargetMeshBox.Diag());
//        GLDraw::glTranslate(-TargetMeshBox.Center());
//    }else
//    {
//        GLDraw::glScale(3/SolvedMeshBoxUV.Diag());
//        GLDraw::glTranslate(-SolvedMeshBoxUV.Center());
//    }

//    //bool DrawSurface=true;
//    //    if (showMesh)
//    //    {
//    glPushAttrib(GL_ALL_ATTRIB_BITS);
//    glLineWidth(line_thick);
//    if (DrawRestShape)
//    {
//        if (DrawSolvedMesh)
//        {
//            //GLDraw::glColor(current_mesh_color);
//            GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUV,ConnectivityQuad,
//                                           DrawWire,GLDraw::TrQuad,
//                                           &QuadFaceColorSolved);

//            if (DrawConstraints)
//                DevApprox.GLDrawConstraints(CurrPatch,true);

//        }
//        //if (DrawTargetMesh)
//        //{
//        //    //GLDraw::glColor(target_mesh_color);
//        //    GLDraw::DrawUVMesh<ScalarType>(TargetVertPosUV,Connectivity,
//        //                                   true,GLDraw::TRTriangle,
//        //                                   &FaceColorTarget);
//        //}
//    }
//    else
//    {
//        if (DrawSolvedMesh)
//        {
//            //GLDraw::glColor(current_mesh_color);
//            GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,ConnectivityQuad,
//                                                QuadSolvedFaceNormals,SolvedVertNormal,
//                                                true,DrawWire,true,false,
//                                                GLDraw::TrQuad, &QuadFaceColorSolved);
//            if (DrawConstraints)
//                DevApprox.GLDrawConstraints(CurrPatch);

//            GLDraw::GLDrawEdges<ScalarType>(TargetVertPos,MotorcycleEdges,10);
//        }

//        if (DrawTargetMesh)
//        {
//            //GLDraw::glColor(target_mesh_color);
//            GLDraw::DrawSurfaceMesh<ScalarType>(TargetVertPos,ConnectivityQuad,
//                                                QuadTargetFaceNormals,TargetVertNormal,
//                                                true,DrawWire,true,false,
//                                                GLDraw::TrQuad, &QuadFaceColorTarget);

//            GLDraw::GLDrawEdges<ScalarType>(TargetVertPos,MotorcycleEdges,10);
//        }

//        if ((DrawCrossField)&&(has_cross_field))
//        {
//            ScalarType scaleVal=TargetMeshBox.Diag()*(ScalarType)0.02;
//            if (DrawCross)
//                GLDraw::GLDrawCurvatureField(FaceCurvVisual,scaleVal);

//            //GLDraw::DrawCrossFields<ScalarType>(VertCurvVisual,scaleVal,maxQCrossVert,minQCrossVert);
//            //GLDraw::GLDrawCurvatureField(VertCurvVisual,scaleVal);
//            //GLDraw::DrawCrossFields<ScalarType>(FaceCurv,scaleVal,maxQCrossVert,minQCrossVert);
//        }
//    }
//    glPopAttrib();
//    //}
//}

void GLDrawMesh()
{
    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);

    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();

    gluPerspective(40, (GLdouble)display_w/(GLdouble)display_h, 0.1, 100);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(0,0,3.5f,   0,0,0,   0,1,0);

    if (!DrawRestShape)
    {
        trackball.GetView();
        trackball.Apply();
    }
    else
    {
        trackballUV.GetView();
        trackballUV.Apply();
    }

    glDisable(GL_CULL_FACE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

    if (!DrawRestShape)
    {
        GLDraw::glScale(3/TargetMeshBox.Diag());
        GLDraw::glTranslate(-TargetMeshBox.Center());
    }else
    {
        GLDraw::glScale(3/SolvedMeshBoxUV.Diag());
        GLDraw::glTranslate(-SolvedMeshBoxUV.Center());
    }

    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glLineWidth(line_thick);
    if (DrawRestShape)
    {
        if (DrawSolvedMesh)
        {
            if (has_triangle_mesh)
                GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUV,ConnectivityMesh,
                                               DrawWire,true,GLDraw::TRTriangle,
                                               &FaceColorSolved);
            else
                GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUV,ConnectivityMesh,
                                               DrawWire,true,GLDraw::TrQuad,
                                               &FaceColorSolved);
        }
        if (DrawQuadMesh)
            GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUVQuad,ConnectivityMeshQuad,
                                           true,false,GLDraw::TrQuad,
                                           &FaceColorSolved);
    }
    else
    {

        if (DrawQuadMesh)
        {
            GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPosQuad,ConnectivityMeshQuad,
                                                SolvedFaceNormalsQuad,SolvedVertNormalQuad,
                                                true,true,true,false,
                                                GLDraw::TrQuad,&FaceColorQuad);
        }

        if (DrawSolvedMesh)
        {
            if (has_triangle_mesh)
                GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,ConnectivityMesh,
                                                    SolvedFaceNormals,SolvedVertNormal,
                                                    true,DrawWire,true,false,
                                                    GLDraw::TRTriangle, &FaceColorSolved);
            else
                GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,ConnectivityMesh,
                                                    SolvedFaceNormals,SolvedVertNormal,
                                                    true,DrawWire,true,false,
                                                    GLDraw::TrQuad, &FaceColorSolved);

            GLDraw::GLDrawEdges<ScalarType>(SolvedVertPos,MotorcycleEdges,10);
        }

        if (DrawTargetMesh)
        {
            //GLDraw::glColor(target_mesh_color);
            if (has_triangle_mesh)
                GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,ConnectivityMesh,
                                                    SolvedFaceNormals,SolvedVertNormal,
                                                    true,DrawWire,true,false,
                                                    GLDraw::TRTriangle, &FaceColorSolved);
            else
                GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,ConnectivityMesh,
                                                    SolvedFaceNormals,SolvedVertNormal,
                                                    true,DrawWire,true,false,
                                                    GLDraw::TrQuad, &FaceColorSolved);

            GLDraw::GLDrawEdges<ScalarType>(TargetVertPos,MotorcycleEdges,10);
        }

        if ((DrawCrossField)&&(has_cross_field))
        {
            ScalarType scaleVal=TargetMeshBox.Diag()*(ScalarType)0.02;
            if (DrawCross)
                GLDraw::GLDrawCurvatureField(FaceCurvVisual,scaleVal);
        }

        if (DrawConstraints)
            DevApprox.GLDrawConstraints(CurrPatch);

    }
    glPopAttrib();
    //}
}

int main(int argc, char *argv[])
{

    //oss<<"Initialized Log Window"<<std::endl;
    //AScene.SetOutputStream(&oss);
    if (argc<2)
    {
        std::cout<<"*** ERROR INPUT ARGUMENTS ***"<<std::endl;
        exit(0);
    }
    PathTargetMesh=std::string(argv[1]);
    LoadMesh();
    if (argc==3)
    {
        PathMotorcycle=std::string(argv[2]);
        LoadMotorcycle_edges();
        has_split_patch=false;
        //SplitByPaths();
    }
    else
    {
        has_split_patch=true;
    }
    //    InitTriangleMeshFormQuad();
    //    HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(SolvedVertPos,ConnectivityTris,SolvedVertPosUV);
    //    SolvedMeshBoxUV.Init(SolvedVertPosUV);

    //    DevApprox.Init();
    //    CurrenUVDirItem=std::vector<int>(DevApprox.NumComponents,1);

    //    std::cout<<"Done "<<std::endl;
    std::cout<<"Updating Color "<<std::endl;
    UpdateColorMesh();

    InitGLFW_Window();

    InitIMGui();

    trackball.center=Geo::Point3<float>(0, 0, 0);
    trackball.radius= 1;

    trackballUV.center=Geo::Point3<float>(0, 0, 0);
    trackballUV.radius= 1;

    //trackball.SetSpinnable(true);

    glewInit();
    // Main loop

    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        SetRenderBar();

        // Rendering
        ImGui::Render();

        GLDrawMesh();

        // If you are using this code with non-legacy OpenGL header/contexts (which you should not, prefer using imgui_impl_opengl3.cpp!!),
        // you may need to backup/reset/restore other state, e.g. for current shader using the commented lines below.
        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

        glfwMakeContextCurrent(window);
        glfwSwapBuffers(window);
    }

    // Cleanup
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}
