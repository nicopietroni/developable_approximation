#include <GL/glew.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"
#include <stdio.h>
#include <UI/orbitball.h>
// #include "ImGuiFileBrowser.h"

#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION
#endif

#include <GLFW/glfw3.h>
#include "IO/io_obj.h"
#include "IO/io_field.h"
#include <point3.h>
#include <box3.h>
#include <GL_functions/GLDrawMesh.h>
#include <GL_functions/GLPick.h>
// #include "developable/developable_contraints.h"
#include "../developable_include/developable_approximation.h"
#include "../developable_include/developable_patch.h"
#include <solve/linear_constraint.h>
#include <IO/file_path_functions.h>
#include <color_functions.h>
// #include <point_match.h>
#include <best_rotation.h>
#include <mesh_functions.h>
// #include "developable/developable_statistics.h"
// #include "developable/developable_decomposition_conditions.h"
#include <GL_functions/GLDrawField.h>
// #include <smooth_cross_field.h>
#include <mesh_sampling.h>
#include <smooth_mesh.h>
#include <color_functions.h>
#include <quadrangulation.h>
#include <UV_multi_patch_param.h>
#include <UV_utils.h>
#include <UV_distortion.h>
#include <connectivity.h>
#include "pos3.h"
#include "../developable_include/GL_developable.h"
#include "edge_mesh_functions.h"
#include "../developable_include/boundary_deformer.h"
//#include "../developable_include/boundary_align_ruling_sampler.h"
#include "../developable_include/boundary_distance_field_ruling_sampler.h"

// #include "../developable_include/developable_remesh.h"

typedef double ScalarType;

GLFWwindow *window;
std::string PathTargetMesh;
std::string PathField;
std::string PathLayout;
// std::string PathMotorcycle;
// std::string PathRestMesh;
UI::OrbitBall trackball, trackballUV;
// imgui_addons::ImGuiFileBrowser file_dialog;
// std::ostringstream oss;
ImVec4 clear_color = ImVec4(1.0f, 1.0f, 1.0f, 1.00f);

Geo::Point3<ScalarType> target_mesh_color(0.79, 0.9, 0.87);
Geo::Point3<ScalarType> solved_mesh_color(0.9, 0.79, 0.87);

// ImVec4 mesh_color = ImVec4(0.79f, 0.9f, 0.87f, 1.00f);
float line_thick = 1.f;
int selected_rend_item = 5;

// [Win32] Our example includes a copy of glfw3.lib pre-compiled with VS2010 to maximize ease of testing and compatibility with old VS compilers.
// To link with VS2010-era libraries, VS2015+ requires linking with legacy_stdio_definitions.lib, which we do using this pragma.
// Your own project should not be affected, as you are likely to link with a newer binary of GLFW that is adequate for your version of Visual Studio.
#if defined(_MSC_VER) && (_MSC_VER >= 1900) && !defined(IMGUI_DISABLE_WIN32_FUNCTIONS)
#pragma comment(lib, "legacy_stdio_definitions")
#endif

// the target position of the mesh
std::vector<Geo::Point3<ScalarType>> TargetVertPos0;
std::vector<Geo::Point3<ScalarType>> TargetVertPos;
std::vector<Geo::Point3<ScalarType>> SolvedVertPos;
std::vector<std::vector<int>> ConnectivityTriMesh;
std::vector<std::vector<int>> NextFTriM, NextETriM;

// connected components
std::vector<std::vector<int>> CComponents;

// normals
std::vector<Geo::Point3<ScalarType>> SolvedFaceNormals;
std::vector<Geo::Point3<ScalarType>> SolvedVertNormal;
std::vector<Geo::Point3<ScalarType>> TargetFaceNormals;
std::vector<Geo::Point3<ScalarType>> TargetVertNormal;

// the bounding box
Geo::Box3<ScalarType> TriMeshBox;

// UV positions
std::vector<Geo::Point2<ScalarType>> TargetVertPosUV;
std::vector<Geo::Point2<ScalarType>> SolvedVertPosUV;
Geo::Box2<ScalarType> TriMeshBoxUV;

typedef typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;
std::vector<std::pair<int, int>> DevelopableEdges;
std::vector<BendingConstrType> BendConstrEdges;
std::vector<Geo::Point3<ScalarType>> RefinedSolvedVertPos;
std::vector<Geo::Point3<ScalarType>> RefinedTargetVertPos;
std::vector<std::vector<int>> RefinedConnectivityTriMesh;
std::vector<Geo::Point2<ScalarType>> RefinedTargetVertPosUV;
std::vector<Geo::Point2<ScalarType>> RefinedSolvedVertPosUV;
std::vector<std::vector<int>> NextFTriRefM, NextETriRefM;

std::vector<Geo::Point3<ScalarType>> RefinedSolvedFaceNormals;
std::vector<Geo::Point3<ScalarType>> RefinedSolvedVertNormal;
std::vector<Geo::Point3<ScalarType>> RefinedTargetFaceNormals;
std::vector<Geo::Point3<ScalarType>> RefinedTargetVertNormal;

////connectivity
// std::vector<std::vector<int> > ConnectivityMesh;
////face normal target
// std::vector<Geo::Point3<ScalarType> > TargetFaceNormals;
// std::vector<Geo::Point3<ScalarType> > TargetVertNormal;

////face normal solved
// std::vector<Geo::Point3<ScalarType> > SolvedFaceNormals;
// std::vector<Geo::Point3<ScalarType> > SolvedVertNormal;

////QUAD SAMPLED MESH
////the target position of the mesh
// std::vector<Geo::Point3<ScalarType > > TargetVertPosQuad;
////solved vertices positions
// std::vector<Geo::Point3<ScalarType > > SolvedVertPosQuad;

////solved UV positions
// std::vector<Geo::Point2<ScalarType> > RestVertPosUVQuad;
// std::vector<Geo::Point2<ScalarType> > SolvedVertPosUVQuad;
////connectivity
// std::vector<std::vector<int> > ConnectivityMeshQuad;
////face normal target
// std::vector<Geo::Point3<ScalarType> > TargetFaceNormalsQuad;
// std::vector<Geo::Point3<ScalarType> > TargetVertNormalQuad;
////face normal solved
// std::vector<Geo::Point3<ScalarType> > SolvedFaceNormalsQuad;
// std::vector<Geo::Point3<ScalarType> > SolvedVertNormalQuad;
////END SAMPLED MESH

////the bounding boxes for visualization
// Geo::Box3<ScalarType> TargetMeshBox;
// Geo::Box3<ScalarType> SolvedMeshBox;
// Geo::Box2<ScalarType> SolvedMeshBoxUV;

// std::vector<std::vector<int> > CComponentsQuad;

bool DrawUV = false;

bool DrawCrossField = true;
bool DrawSingularities = true;

bool DrawMesh = true;
bool DrawEdgeMeshSolved = true;
bool DrawEdgeMeshTarget = true;

bool DrawConstraints = true;
bool DrawBoundaries = true;
bool DrawRefinedMesh = false;
bool DrawInputMesh = true;
bool DrawSolvedForm = true;
bool DrawTargetForm = true;

int currMeshItem = 0;
int currShapeItem = 0;
// bool DrawMotorCycle=true;

std::vector<int> CurrenUVDirItem;
int CurrWSel = 1;
int CurrMetSel = 0;
int currentColorItem = 0;
int oldColorItem = currentColorItem;

std::vector<Geo::Point3<ScalarType>> FaceColorTarget;
std::vector<Geo::Point3<ScalarType>> FaceColorSolved;

ScalarType MaxVal = 0;
ScalarType AvgVal = 0;

// per vertex curvature Field
std::vector<Field::CrossF<ScalarType>> VertCurv;
std::vector<Field::CrossF<ScalarType>> FaceCurv;
std::vector<int> SingIndex;
std::vector<int> SingValue;
std::vector<Field::CrossF<ScalarType>> FaceCurvUV;

// bool has_motorcycle=false;
// bool has_triangle_mesh=false;
bool has_patc_layout = false;
// bool has_cross_field=false;
bool HasUVMapping = false;
bool HasQuadMesh = false;
bool HasDevInitialized = false;

// int CurrKernelVisualCross=1;
// int OldCurrKernelVisualCross=CurrKernelVisualCross;

// std::vector<Field::CrossF<ScalarType> > VertCurvVisual;
std::vector<Field::CrossF<ScalarType>> FaceCurvVisual;
std::vector<int> PatchCorners;

int CurrPatch = 0;

int ParamType = 1;
int MaxArapSteps = 10;

int curr_comp = -1;

// std::vector<int> OrigToRefined;
//////the developable approximation
DevelopableApproximation<ScalarType> DevApprox(RefinedTargetVertPos, RefinedSolvedVertPos,
                                               RefinedConnectivityTriMesh, DevelopableEdges,
                                               BendConstrEdges);

// DevelopableStatistics<ScalarType> DevStats(TargetVertPos,SolvedVertPos,SolvedVertPosUV,ConnectivityMesh);

void UpdateColorByCC()
{
    FaceColorTarget = std::vector<Geo::Point3<ScalarType>>(ConnectivityTriMesh.size(), target_mesh_color);
    FaceColorSolved = std::vector<Geo::Point3<ScalarType>>(ConnectivityTriMesh.size(), solved_mesh_color);

    std::cout << "Size Components:" << CComponents.size() << std::endl;
    if (CComponents.size() >= 2)
    {
        for (size_t i = 0; i < CComponents.size(); i++)
        {
            Geo::Point3<ScalarType> ColPart = Geo::ScatterColor<ScalarType>(CComponents.size(), i);
            for (size_t j = 0; j < CComponents[i].size(); j++)
            {
                int IndexF = CComponents[i][j];
                FaceColorTarget[IndexF] = ColPart;
                FaceColorSolved[IndexF] = ColPart;
            }
        }
    }

    //    FaceColorQuad=std::vector<Geo::Point3<ScalarType> >(ConnectivityMeshQuad.size(),solved_mesh_color);

    //    if (CComponents.size()>=2)
    //    {
    //        for (size_t i=0;i<CComponentsQuad.size();i++)
    //        {
    //            Geo::Point3<ScalarType> ColPart=Geo::ScatterColor<ScalarType>(CComponentsQuad.size(),i);
    //            for (size_t j=0;j<CComponentsQuad[i].size();j++)
    //            {
    //                int IndexF=CComponentsQuad[i][j];
    //                FaceColorQuad[IndexF]=ColPart;
    //            }
    //        }
    //    }
}

void UpdateSolvedMeshFromQuad()
{

    //    bool has_interpolated=Geo::UVUtils<ScalarType>::Interpolate3DPosFromUV(RestVertPosUV,SolvedVertPosUVQuad,
    //                                                                           SolvedVertPosQuad, ConnectivityMeshQuad,
    //                                                                           SolvedVertPos);
    //    assert(has_interpolated);
}

void UpdateNormalMesh()
{
    Geo::ComputeNormals(SolvedVertPos, ConnectivityTriMesh,
                        SolvedFaceNormals, SolvedVertNormal);

    Geo::ComputeNormals(TargetVertPos, ConnectivityTriMesh,
                        TargetFaceNormals, TargetVertNormal);

    Geo::ComputeNormals(RefinedSolvedVertPos, RefinedConnectivityTriMesh,
                        RefinedSolvedFaceNormals, RefinedSolvedVertNormal);

    Geo::ComputeNormals(RefinedTargetVertPos, RefinedConnectivityTriMesh,
                        RefinedTargetFaceNormals, RefinedTargetVertNormal);
}

void UpdateNormalMeshQuad()
{
    //    Geo::ComputeNormals(SolvedVertPosQuad,ConnectivityMeshQuad,
    //                        SolvedFaceNormalsQuad,SolvedVertNormalQuad);

    //    Geo::ComputeNormals(TargetVertPosQuad,ConnectivityMeshQuad,
    //                        TargetFaceNormalsQuad,TargetVertNormalQuad);
}

////subsample cross field for visualization
// void UpdateVisualCross()
//{
//     if (CurrKernelVisualCross==0)
//     {
//         //VertCurvVisual=VertCurv;
//         FaceCurvVisual=FaceCurv;
//         return;
//     }

//    std::vector<int> Selected;
//    Geo::MeshSampling<ScalarType>::SampleFaces(ConnectivityMesh,CurrKernelVisualCross,Selected);
//    FaceCurvVisual.clear();
//    for (size_t i=0;i<Selected.size();i++)
//    {
//        int IndexV=Selected[i];
//        FaceCurvVisual.push_back(FaceCurv[IndexV]);
//    }
//}

void UpdateColorMesh()
{
    FaceColorTarget = std::vector<Geo::Point3<ScalarType>>(ConnectivityTriMesh.size(), target_mesh_color);
    FaceColorSolved = std::vector<Geo::Point3<ScalarType>>(ConnectivityTriMesh.size(), solved_mesh_color);

    //    switch(currentColorItem)
    //    {
    //    case 0://Uniform
    //        std::cout<<"DE BOIA"<<std::endl;
    //        UpdateColorByCC();
    //        break;
    //    case 1://Angle Distortion
    //        if (HasUVMapping)
    //            DevStats.GetFaceSolvedColorByUVDistortion(FaceColorSolved,Geo::UVDistortion<ScalarType>::AngleDist);
    //        //UpdateQuadColorFromTris();
    //        break;
    //    case 2://Area Distortion
    //        if (HasUVMapping)
    //            DevStats.GetFaceSolvedColorByUVDistortion(FaceColorSolved,Geo::UVDistortion<ScalarType>::AreaDist);
    //        //UpdateQuadColorFromTris();
    //        break;
    //    case 3://Edge Distortion
    //        if (HasUVMapping)
    //            DevStats.GetFaceSolvedColorByUVDistortion(FaceColorSolved,Geo::UVDistortion<ScalarType>::EdgeDist);
    //        //UpdateQuadColorFromTris();
    //        break;
    //    case 4://Scaled Jacobian
    //        if (HasUVMapping)
    //            DevStats.GetFaceSolvedColorByUVDistortion(FaceColorSolved,Geo::UVDistortion<ScalarType>::ScaledJacobianDist);
    //        //UpdateQuadColorFromTris();
    //        break;
    //    case 5://DistanceError
    //        if (HasUVMapping)
    //            DevStats.GetFaceColorByDistance(FaceColorSolved);
    //        //UpdateQuadColorFromTris();
    //        break;
    //    default:
    //        assert(0);
    //    }
}

ScalarType minQCross, maxQCross;

// void InitCrossField()
//{
//     int Nring=4;
//     ComputeCurvatureField<ScalarType>(TargetVertPos,ConnectivityMesh,
//                                       TargetFaceNormals,TargetVertNormal,
//                                       VertCurv,FaceCurv,Nring);

//    Field::CrossF<ScalarType>::getMinMaxQ(VertCurv,minQCrossVert,maxQCrossVert);
//    has_cross_field=true;
//    UpdateVisualCross();
//}

std::vector<Geo::Point3<ScalarType>> EdgePosTarget;
std::vector<Geo::Point3<ScalarType>> EdgePosSolved;
std::vector<std::pair<int, int>> EdgesMesh;

std::vector<int> BoundIdx;
std::vector<Geo::Point3<ScalarType>> TargetP;

// void ExtractMeshBoundary()
// {
//     BoundIdx.clear();
//     TargetP.clear();

//     //TargetVertPos=TargetVertPos0;
//     Geo::EdgeMeshFunctions<ScalarType>::ExtractFromMeshBoundary(RefinedSolvedVertPos, RefinedConnectivityTriMesh, EdgePosSolved, EdgesMesh);
//     Geo::EdgeMeshFunctions<ScalarType>::ExtractFromMeshBoundary(RefinedTargetVertPos, RefinedConnectivityTriMesh, EdgePosTarget, EdgesMesh);

//     std::map<Geo::Point3<ScalarType>,int> TargetEMap;
//     for (size_t i=0;i<EdgePosTarget.size();i++)
//         TargetEMap[EdgePosTarget[i]]=i;

//     for (size_t i=0;i<RefinedTargetVertPos.size();i++)
//     {
//         if (TargetEMap.count(RefinedTargetVertPos[i])==0)continue;
//         int IndexV=TargetEMap[RefinedTargetVertPos[i]];
//         BoundIdx.push_back(i);
//         TargetP.push_back(EdgePosSolved[IndexV]);
//     }
//     std::cout<<"size:"<<BoundIdx.size()<<std::endl;
// }

void ExtractMeshBoundary()
{
    BoundIdx.clear();
    TargetP.clear();

    std::map<Geo::Point3<ScalarType>, std::vector<int>> PosToIDX;
    for (size_t i = 0; i < RefinedTargetVertPos.size(); i++)
        PosToIDX[RefinedTargetVertPos[i]].push_back(i);

    std::vector<Geo::Point3<ScalarType>> UnifiedSolvedPos;
    for (size_t i = 0; i < RefinedTargetVertPos.size(); i++)
    {
        Geo::Point3<ScalarType> CurrP = RefinedTargetVertPos[i];
        assert(PosToIDX.count(CurrP) > 0);
        Geo::Point3<ScalarType> NewP(0, 0, 0);
        int NewPnum = 0;
        for (size_t j = 0; j < PosToIDX[CurrP].size(); j++)
        {
            int NewIdx = PosToIDX[CurrP][j];
            NewP += RefinedSolvedVertPos[NewIdx];
            NewPnum++;
        }
        UnifiedSolvedPos.push_back(NewP / NewPnum);
    }

    // TargetVertPos=TargetVertPos0;
    Geo::EdgeMeshFunctions<ScalarType>::ExtractFromMeshBoundary(UnifiedSolvedPos, RefinedConnectivityTriMesh, EdgePosSolved, EdgesMesh);
    Geo::EdgeMeshFunctions<ScalarType>::ExtractFromMeshBoundary(RefinedTargetVertPos, RefinedConnectivityTriMesh, EdgePosTarget, EdgesMesh);

    std::map<Geo::Point3<ScalarType>, int> TargetEMap;
    for (size_t i = 0; i < EdgePosTarget.size(); i++)
        TargetEMap[EdgePosTarget[i]] = i;

    for (size_t i = 0; i < RefinedTargetVertPos.size(); i++)
    {
        if (TargetEMap.count(RefinedTargetVertPos[i]) == 0)
            continue;
        int IndexV = TargetEMap[RefinedTargetVertPos[i]];
        BoundIdx.push_back(i);
        TargetP.push_back(EdgePosSolved[IndexV]);
    }
    std::cout << "size:" << BoundIdx.size() << std::endl;
}

void MatchBoundary()
{
    // TargetVertPos=TargetVertPos0;
    std::vector<Geo::Point3<ScalarType>> DeformedMeshPos;
    BoundaryDeformer<ScalarType>::MatchBoundary(EdgePosTarget, EdgePosSolved, TargetVertPos, ConnectivityTriMesh, DeformedMeshPos);
    TargetVertPos = DeformedMeshPos;
    SolvedVertPos = TargetVertPos;
    Geo::ComputeNormals(TargetVertPos, ConnectivityTriMesh, TargetFaceNormals, TargetVertNormal);
}

void TrasferDeformationFromRefined()
{
    std::map<Geo::Point3<ScalarType>, std::vector<int>> PosToIDX;
    for (size_t i = 0; i < RefinedTargetVertPos.size(); i++)
        PosToIDX[RefinedTargetVertPos[i]].push_back(i);

    for (size_t i = 0; i < TargetVertPos.size(); i++)
    {
        Geo::Point3<ScalarType> CurrP = TargetVertPos[i];
        assert(PosToIDX.count(CurrP) > 0);
        Geo::Point3<ScalarType> NewP(0, 0, 0);
        int NewPnum = 0;
        for (size_t j = 0; j < PosToIDX[CurrP].size(); j++)
        {
            int NewIdx = PosToIDX[CurrP][j];
            NewP += RefinedSolvedVertPos[NewIdx];
            NewPnum++;
        }
        SolvedVertPos[i] = NewP / NewPnum;
    }
    // for (size_t i=0;i<SolvedVertPos.size();i++)
    // {
    //     int IndexRef=OrigToRefined[i];
    //     Geo::Point3<ScalarType> NewP=RefinedSolvedVertPos[IndexRef];
    //     SolvedVertPos[i]=NewP;
    // }
}

void ParametrizePatches()
{
    //    //std::cout<<"Parametrizing"<<std::endl;
    assert((ParamType >= 0) || (ParamType < 3));
    // Geo::UVMultiPatchParam<ScalarType>::MultiPatchParameters MParthPar;
    // if (ParamType==0)
    // {
    //     MParthPar.ParamType = Geo::UVUtils<ScalarType>::UVLSConformal;
    //     Parametrize(const std::vector<Geo::Point3<ScalarType>> &VertPos,
    //                             const std::vector<std::vector<int>> &Faces,
    //                             std::vector<Geo::Point2<ScalarType>> &VertUV,
    //                             MultiPatchParameters MPatchParam = MultiPatchParameters())

    //     HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::Parametrize(TargetVertPos,
    //                                                                  ConnectivityTriMesh,
    //                                                                  TargetVertPosUV,true,true,
    //                                                            MaxArapSteps);
    // }
    // if (ParamType==1)
    // {
    //     HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(TargetVertPos,
    //                                                                             ConnectivityTriMesh,
    //                                                                             TargetVertPosUV,true);
    // }
    // if (ParamType==2)
    // {
    //     HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::Tutte(TargetVertPos,
    //                                                             ConnectivityTriMesh,
    //                                                             PatchCorners,TargetVertPosUV,
    //                                                             true);
    // }
    Geo::UVMultiPatchParam<ScalarType>::MultiPatchParameters MPP;
    if (ParamType == 0)
        MPP.ParamType = Geo::UVUtils<ScalarType>::UVArap;
    if (ParamType == 1)
        MPP.ParamType = Geo::UVUtils<ScalarType>::UVLSConformal;
    if (ParamType == 2)
        MPP.ParamType = Geo::UVUtils<ScalarType>::UVPoisson;
    if (ParamType == 3)
        MPP.ParamType = Geo::UVUtils<ScalarType>::UVTutte;

    MPP.CornerIdx = PatchCorners;
    MPP.border_size = 0;
    HasUVMapping = Geo::UVMultiPatchParam<ScalarType>::Parametrize(TargetVertPos,
                                                                   ConnectivityTriMesh,
                                                                   TargetVertPosUV, MPP);

    TriMeshBoxUV.Init(TargetVertPosUV);
    // std::cout<<"Done!"<<std::endl;
    SolvedVertPosUV = TargetVertPosUV;

    RotateCrossesToUV<ScalarType>(TargetVertPos, ConnectivityTriMesh,
                                  SolvedVertPosUV, FaceCurv, FaceCurvUV);

    //    std::vector<Geo::Point3<ScalarType> > UVToSave;
    //    for (size_t i=0;i<RestVertPosUV.size();i++)
    //    {
    //        Geo::Point3<ScalarType> pos_3d(RestVertPosUV[i].X,RestVertPosUV[i].Y,0);
    //        UVToSave.push_back(pos_3d);
    //    }

    //        //WriteOBJ<ScalarType>("Param2D.obj",UVToSave,ConnectivityMesh);
    //        std::vector<Field::CrossF<ScalarType> > VertFieldTest;
    //        WriteField<ScalarType>(std::string("field2D.obj"),VertFieldTest,FaceCurvUV);
}

std::vector<std::vector<Geo::Point3<ScalarType>>> SubMeshesVertPos3D;
std::vector<std::vector<std::vector<int>>> SubMeshesFaces;
std::vector<std::vector<int>> OriginalV;
std::vector<std::vector<int>> OriginalF;
std::vector<std::vector<int>> SubMeshesCorners;

std::vector<std::vector<Geo::Point2<ScalarType>>> SubMeshVertPosUV;
std::vector<std::vector<Field::CrossF<ScalarType>>> SubMeshCross3D, SubMeshCrossUV;
std::vector<std::vector<std::pair<int, int>>> SubMeshDevelopableEdges;

std::vector<std::vector<BendingConstrType>> SubMeshBendConstrEdges;

// std::vector<Geo::Point3<ScalarType> > BorderPos;
std::vector<Geo::Point3<ScalarType>> FixedPos;

void PrepareSubMeshes()
{
    SubMeshesVertPos3D.clear();
    SubMeshesFaces.clear();
    OriginalV.clear();
    OriginalF.clear();
    SubMeshVertPosUV.clear();
    SubMeshCross3D.clear();
    SubMeshCrossUV.clear();
    SubMeshesCorners.clear();

    std::set<Geo::Point3<ScalarType>> CornerPosSet;
    for (size_t i = 0; i < PatchCorners.size(); i++)
    {
        int IndexC = PatchCorners[i];
        assert(IndexC >= 0);
        assert(IndexC < (int)TargetVertPos.size());
        Geo::Point3<ScalarType> Pos = TargetVertPos[IndexC];
        CornerPosSet.insert(Pos);
    }

    // split into submeshes
    SplitByFFConnectedComponenent<ScalarType>(TargetVertPos, ConnectivityTriMesh, NextFTriM,
                                              NextETriM, SubMeshesVertPos3D, SubMeshesFaces,
                                              OriginalV, OriginalF);

    int NumComponents = SubMeshesVertPos3D.size();

    // then cycle over each component
    SubMeshVertPosUV.resize(NumComponents);
    SubMeshCross3D.resize(NumComponents);
    SubMeshCrossUV.resize(NumComponents);
    for (int c = 0; c < NumComponents; c++)
    {
        SubMeshesCorners.resize(SubMeshesCorners.size() + 1);

        for (size_t f = 0; f < SubMeshesFaces[c].size(); f++)
        {
            int IndexFOrig = OriginalF[c][f];
            assert(IndexFOrig >= 0);
            assert(IndexFOrig < (int)FaceCurv.size());
            SubMeshCross3D[c].push_back(FaceCurv[IndexFOrig]);
            assert(IndexFOrig < (int)FaceCurvUV.size());
            SubMeshCrossUV[c].push_back(FaceCurvUV[IndexFOrig]);
        }

        for (size_t v = 0; v < SubMeshesVertPos3D[c].size(); v++)
        {
            int IndexVOrig = OriginalV[c][v];
            assert(IndexVOrig >= 0);
            assert(IndexVOrig < (int)TargetVertPosUV.size());
            SubMeshVertPosUV[c].push_back(TargetVertPosUV[IndexVOrig]);
        }

        // then get the sorted boundary
        std::vector<std::vector<int>> NextFP, NextEP;
        Geo::getFFAdjacency(SubMeshesFaces[c], NextFP, NextEP);
        std::vector<std::vector<int>> BorderVIdx;
        getBorderSequncesVert(SubMeshesFaces[c], NextFP, NextEP, BorderVIdx);
        assert(BorderVIdx.size() == 1);
        for (size_t i = 0; i < BorderVIdx[0].size(); i++)
        {
            int IndexV = BorderVIdx[0][i];
            assert(IndexV >= 0);
            assert(IndexV < (int)SubMeshesVertPos3D[c].size());
            Geo::Point3<ScalarType> CurrP = SubMeshesVertPos3D[c][IndexV];
            if (CornerPosSet.count(CurrP) == 0)
                continue;
            SubMeshesCorners.back().push_back(IndexV);
        }
    }

    FixedPos.clear();
    // BorderPos.clear();

    //    std::vector<size_t> BorderV;
    //    Geo::getBorderVert(ConnectivityTriMesh,NextFTriM,BorderV);
    //    std::map<Geo::Point3<ScalarType>,int> BorderCount;
    //    for (size_t i=0;i<BorderV.size();i++)
    //    {
    //        Geo::Point3<ScalarType> P=TargetVertPos[BorderV[i]];
    //        BorderCount[P]++;
    //    }

    //    for (size_t i=0;i<BorderV.size();i++)
    //    {
    //        Geo::Point3<ScalarType> P=TargetVertPos[BorderV[i]];
    //        assert(BorderCount.count(P)>0);
    //        if(BorderCount[P]==1)BorderPos.push_back(P);
    //    }

    std::vector<Geo::Point3<ScalarType>> TestVertPos = TargetVertPos;
    std::vector<std::vector<int>> TestConnectivityTriMesh = ConnectivityTriMesh;
    RemoveDuplicatedVert(TestVertPos, TestConnectivityTriMesh);

    std::vector<size_t> BorderV1;
    std::vector<std::vector<int>> NextF;
    std::vector<std::vector<int>> NextE;
    Geo::getFFAdjacency(TestConnectivityTriMesh, NextF, NextE);
    Geo::getBorderVert(TestConnectivityTriMesh, NextFTriM, BorderV1);
    for (size_t i = 0; i < BorderV1.size(); i++)
    {
        Geo::Point3<ScalarType> CurrP = TestVertPos[BorderV1[i]];
        if (CornerPosSet.count(CurrP) > 0)
            FixedPos.push_back(CurrP);
    }
    //    std::set<Geo::Point3<ScalarType> > BorderPosSet(BorderPos.begin(),BorderPos.end());
    //    for (size_t i=0;i<PatchCorners.size();i++)
    //    {
    //        Geo::Point3<ScalarType> CurrP=TargetVertPos[PatchCorners[i]];
    //        if (BorderPosSet.count(CurrP)==0)continue;
    //        FixedPos.push_back(CurrP);
    //    }
}

// // int FirstV = 0;
// std::vector<Geo::Segment2<ScalarType>> TestSegNew;
// void GLDrawTestSegmentNew()
// {
//     for (size_t j = 0; j < TestSegNew.size(); j++)
//     {
//         Geo::Segment2<ScalarType> Seg = TestSegNew[j];
//         GLDraw::GLDrawSegment<ScalarType>(Seg.P(0), Seg.P(1), 4, -1,
//                                           Geo::Point3<ScalarType>(0, 0, 0),
//                                           Geo::Point3<ScalarType>(0, 0, 1));
//     }
// }

// void TestAlign()
// {
//     ScalarType StepSize=TriMeshBox.Diag()*0.02;
//     for (int c = 0; c < SubMeshVertPosUV.size(); c++)
//     {
//         Geo::Box2<ScalarType> BB;
//         BB.Init(SubMeshVertPosUV[c]);

//         if (SubMeshesCorners[c].size() < 3)
//             continue;

//         std::vector<Geo::Segment2<ScalarType>> SampledSeg;
//         std::pair<int, int> E0, E1;
//         if (SubMeshesCorners[c].size() == 3)
//         {
//             E0 = std::pair<int, int>(SubMeshesCorners[c][0], SubMeshesCorners[c][1]);
//             E1 = std::pair<int, int>(SubMeshesCorners[c][1], SubMeshesCorners[c][0]);
//         }
//         else
//         {
//             E0 = std::pair<int, int>(SubMeshesCorners[c][0], SubMeshesCorners[c][1]);
//             E1 = std::pair<int, int>(SubMeshesCorners[c][2], SubMeshesCorners[c][3]);
//         }
//         BAlignRulingSampler<ScalarType>::DeriveSegments(SubMeshVertPosUV[c], SubMeshesFaces[c], SubMeshesCorners[c],
//                                                         E0, E1, StepSize, SampledSeg);
//         TestSegNew.insert(TestSegNew.end(), SampledSeg.begin(), SampledSeg.end());
//     }

//     for (int c = 0; c < SubMeshVertPosUV.size(); c++)
//     {
//         for (int i = 0; i < OriginalV[c].size(); i++)
//         {
//             int IndexOr = OriginalV[c][i];
//             SolvedVertPosUV[IndexOr] = SubMeshVertPosUV[c][i];
//         }
//     }
// }

// void TestBorderRul()
// {
//     ScalarType StepSize=TriMeshBox.Diag()*0.02;
//     for (int c = 0; c < SubMeshVertPosUV.size(); c++)
//     {
//         Geo::Box2<ScalarType> BB;
//         BB.Init(SubMeshVertPosUV[c]);

//         if (SubMeshesCorners[c].size() < 3)
//             continue;

//         std::vector<Geo::Segment2<ScalarType>> SampledSeg;
//         std::pair<int, int> E0, E1;
//         // if (SubMeshesCorners[c].size() == 3)
//         // {
//         //     E0 = std::pair<int, int>(SubMeshesCorners[c][0], SubMeshesCorners[c][1]);
//         //     E1 = std::pair<int, int>(SubMeshesCorners[c][1], SubMeshesCorners[c][0]);
//         // }
//         // else
//         // {
//             E0 = std::pair<int, int>(SubMeshesCorners[c][0], SubMeshesCorners[c][1]);
//             E1 = std::pair<int, int>(SubMeshesCorners[c][2], SubMeshesCorners[c][3]);
//         //}
//         BDistanceRulingSampler<ScalarType>::DeriveSegments(SubMeshVertPosUV[c], SubMeshesFaces[c], SubMeshesCorners[c],
//                                                             E0, E1, StepSize, SampledSeg);
//         TestSegNew.insert(TestSegNew.end(), SampledSeg.begin(), SampledSeg.end());
//     }

//     for (int c = 0; c < SubMeshVertPosUV.size(); c++)
//     {
//         for (int i = 0; i < OriginalV[c].size(); i++)
//         {
//             int IndexOr = OriginalV[c][i];
//             SolvedVertPosUV[IndexOr] = SubMeshVertPosUV[c][i];
//         }
//     }
// }

// std::vector<Geo::Segment2<ScalarType> > SampledSeg;

// void Quadrangulate()
//{
//     RefinedSolvedVertPos.clear();
//     RefinedTargetVertPos.clear();
//     RefinedConnectivityTriMesh.clear();
//     DevelopableEdges.clear();

//    //then cycle over each component
//    int NumComponents=SubMeshesVertPos3D.size();
//    ScalarType RefStep=TriMeshBox.Diag()*0.05;
//    SubMeshDevelopableEdges.resize(NumComponents);

//    std::set<std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > > RefinedE;
//    for (int c=0;c<NumComponents;c++)
//    {

//        assert(c<(int)SubMeshesVertPos3D.size());
//        assert(c<(int)SubMeshVertPosUV.size());
//        assert(c<(int)SubMeshesFaces.size());
//        assert(c<(int)SubMeshCross3D.size());
//        assert(c<(int)SubMeshCrossUV.size());

//        std::vector<std::pair<int,int> > NewEdges;
//        DevelopablePatch<ScalarType>::RefinePatch(SubMeshesVertPos3D[c],
//                                                  SubMeshVertPosUV[c],
//                                                  SubMeshesFaces[c],
//                                                  SubMeshCrossUV[c],
//                                                  RefStep,
//                                                  NewEdges);
//        SubMeshDevelopableEdges[c]=NewEdges;

//        //        WriteOBJ("test.obj",SubMeshesVertPos3D[c],SubMeshesFaces[c]);
//        //        DevelopablePatch<ScalarType>::QuadrangulatePatch(SubMeshVertPosUV[c],SubMeshesFaces[c],
//        //                                                         SubMeshCrossUV[c],SampledSeg);
//    }
//    //    Geo::Quadrangulation<ScalarType>::MultiComponentQuadrangulateRaster(SolvedVertPosUV,
//    //                                                                        SolvedVertPos,
//    //                                                                        ConnectivityMesh,
//    //                                                                        SolvedVertPosUVQuad,
//    //                                                                        SolvedVertPosQuad,
//    //                                                                        ConnectivityMeshQuad);
//    //    RestVertPosUVQuad=SolvedVertPosUVQuad;
//    //    TargetVertPosQuad=SolvedVertPosQuad;
//    //    UpdateNormalMeshQuad();
//    //    HasQuadMesh=true;

//    //    std::vector<std::vector<int> > NextFQ,NextEQ;
//    //    Geo::getFFAdjacency(ConnectivityMeshQuad, NextFQ,NextEQ);
//    //    FFConnectedComponenent(ConnectivityMeshQuad,NextFQ,NextEQ,CComponentsQuad);
//    //    UpdateColorMesh();
//}

// std::vector<Geo::Segment2<ScalarType> > SampledSeg
std::vector<std::vector<std::vector<Geo::Segment2<ScalarType>>>> PatchSegmentsGroups;
std::vector<std::vector<std::vector<Geo::Segment2<ScalarType>>>> PatchSegmentsSide;

int CurrG = 0;
void GLDrawSegmentGroup()
{
    assert(PatchSegmentsGroups.size() == PatchSegmentsSide.size());
    for (size_t i = 0; i < PatchSegmentsGroups.size(); i++)
    {
        if (PatchSegmentsGroups[i].size() == 0)
            continue;
        int LocGroup = (CurrG % PatchSegmentsGroups[i].size());
        for (size_t j = 0; j < PatchSegmentsGroups[i][LocGroup].size(); j++)
        {
            Geo::Segment2<ScalarType> Seg = PatchSegmentsGroups[i][LocGroup][j];
            GLDraw::GLDrawSegment<ScalarType>(Seg.P(0), Seg.P(1), 4, -1,
                                              Geo::Point3<ScalarType>(0, 0, 0),
                                              Geo::Point3<ScalarType>(0, 0, 1));
        }

        // for (size_t j = 0; j < PatchSegmentsSide[i][LocGroup].size(); j++)
        // {
        //     Geo::Segment2<ScalarType> Seg = PatchSegmentsSide[i][LocGroup][j];
        //     GLDraw::GLDrawSegment<ScalarType>(Seg.P(0), Seg.P(1), 15, -1,
        //                                       Geo::Point3<ScalarType>(0, 0, 0),
        //                                       Geo::Point3<ScalarType>(0, 0, 1));
        // }
    }
}
int SamplMethod = 0;
void TestSegments()
{
    // then cycle over each component
    int NumComponents = SubMeshesVertPos3D.size();
    SubMeshDevelopableEdges.resize(NumComponents);

    PatchSegmentsGroups.clear();
    PatchSegmentsSide.clear();
    ScalarType StepSize = TriMeshBox.Diag() * 0.02;
    for (int c = 0; c < NumComponents; c++)
    {

        PatchSegmentsGroups.resize(PatchSegmentsGroups.size() + 1);
        PatchSegmentsSide.resize(PatchSegmentsSide.size() + 1);
        // if (SubMeshesCorners[c].size()<=2)continue;
        if (SubMeshesCorners[c].size() == 2)
        {
            Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
            TriIndex2D.Init(SubMeshVertPosUV[c], SubMeshesFaces[c]);

            DevelopablePatch<ScalarType>::SampleSegGroupsTwoCorners(SubMeshVertPosUV[c],
                                                                    SubMeshesFaces[c],
                                                                    SubMeshesCorners[c], StepSize, TriIndex2D,
                                                                    PatchSegmentsSide[c],
                                                                    PatchSegmentsGroups[c]);
        }
        else
        {
            DevelopablePatch<ScalarType>::SampleType SType;
            if (SamplMethod == 0)
                SType = DevelopablePatch<ScalarType>::STBBorderDist;
            if (SamplMethod == 1)
                SType = DevelopablePatch<ScalarType>::STStochastic;
            // if (SamplMethod == 2)
            //     SType = DevelopablePatch<ScalarType>::STBoundAlign;

            DevelopablePatch<ScalarType>::SampleSegGroups(SubMeshVertPosUV[c],
                                                          SubMeshesFaces[c],
                                                          SubMeshesCorners[c],
                                                          StepSize,
                                                          PatchSegmentsSide[c],
                                                          PatchSegmentsGroups[c], SType);
        }
    }
    std::cout << "DONE" << std::endl;
}

void RefineDevelopability()
{
    RefinedSolvedVertPos.clear();
    RefinedTargetVertPos.clear();
    RefinedConnectivityTriMesh.clear();
    DevelopableEdges.clear();
    BendConstrEdges.clear();
    RefinedTargetVertPosUV.clear();
    RefinedSolvedVertPosUV.clear();
    SubMeshDevelopableEdges.clear();
    SubMeshBendConstrEdges.clear();

    // then cycle over each component
    int NumComponents = SubMeshesVertPos3D.size();
    SubMeshDevelopableEdges.resize(NumComponents);
    SubMeshBendConstrEdges.resize(NumComponents);

    // OrigToRefined.clear();
    // OrigToRefined.resize(SolvedVertPos.size());
    std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> RefinedEPos;
    for (int c = 0; c < NumComponents; c++)
    {

        assert(c < (int)SubMeshesVertPos3D.size());
        assert(c < (int)SubMeshVertPosUV.size());
        assert(c < (int)SubMeshesFaces.size());
        assert(c < (int)SubMeshCross3D.size());
        assert(c < (int)SubMeshCrossUV.size());

        Geo::Box2<ScalarType> UVBoxC;
        UVBoxC.Init(SubMeshVertPosUV[c]);
        std::vector<std::pair<int, int>> NewEdges;
        // ScalarType RefStep=UVBoxC.Diag()*0.1;
        ScalarType RefStep = TriMeshBox.Diag() * 0.01;

        std::vector<BendingConstrType> BendingConstr;
        int size_before_ref = SubMeshesVertPos3D[c].size();
        // std::vector<int> LocalOrigToRefined;
        DevelopablePatch<ScalarType>::RefinePatch(SubMeshesVertPos3D[c], SubMeshVertPosUV[c],
                                                  SubMeshesFaces[c], SubMeshCrossUV[c],
                                                  SubMeshesCorners[c], RefStep, NewEdges, BendingConstr,
                                                  false, false);

        SubMeshDevelopableEdges[c] = NewEdges;
        SubMeshBendConstrEdges[c] = BendingConstr;

        for (size_t i = 0; i < NewEdges.size(); i++)
        {
            int VIdx0 = NewEdges[i].first;
            int VIdx1 = NewEdges[i].second;
            assert(VIdx0 >= 0);
            assert(VIdx1 >= 0);
            assert(VIdx0 < (int)SubMeshesVertPos3D[c].size());
            assert(VIdx1 < (int)SubMeshesVertPos3D[c].size());
            Geo::Point3<ScalarType> Pos0 = SubMeshesVertPos3D[c][VIdx0];
            Geo::Point3<ScalarType> Pos1 = SubMeshesVertPos3D[c][VIdx1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
            RefinedEPos.insert(KeyE);
        }
        int size0 = RefinedTargetVertPos.size();
        AppendMesh(RefinedTargetVertPos, RefinedConnectivityTriMesh, SubMeshesVertPos3D[c], SubMeshesFaces[c]);
        // update the table of correspondences
        // int size1=RefinedTargetVertPos.size();
        //  for (size_t i=0;i<LocalOrigToRefined.size();i++)
        //      OrigToRefined.push_back(LocalOrigToRefined[i]+size0);

        RefinedTargetVertPosUV.insert(RefinedTargetVertPosUV.end(), SubMeshVertPosUV[c].begin(), SubMeshVertPosUV[c].end());
    }

    // std::cout<<"Size Mesh :"<<SolvedVertPos.size()<<std::endl;
    // std::cout<<"Size Table:"<<OrigToRefined.size()<<std::endl;
    // RemoveDuplicatedVert<ScalarType>(RefinedTargetVertPos,RefinedConnectivityTriMesh);
    //    WriteOBJ("testedehboa.obj",RefinedTargetVertPos,RefinedConnectivityTriMesh);
    //    exit(0);
    RefinedSolvedVertPos = RefinedTargetVertPos;
    RefinedSolvedVertPosUV = RefinedTargetVertPosUV;

    Geo::getFFAdjacency(RefinedConnectivityTriMesh, NextFTriRefM, NextETriRefM);

    // then re-add the edges on the complete mesh to visualize the constraints
    for (size_t i = 0; i < RefinedConnectivityTriMesh.size(); i++)
    {
        assert(RefinedConnectivityTriMesh[i].size() == 3);
        for (size_t j = 0; j < 3; j++)
        {
            int VIdx0 = RefinedConnectivityTriMesh[i][j];
            int VIdx1 = RefinedConnectivityTriMesh[i][(j + 1) % 3];
            assert(VIdx0 >= 0);
            assert(VIdx1 >= 0);
            assert(VIdx0 < (int)RefinedTargetVertPos.size());
            assert(VIdx1 < (int)RefinedTargetVertPos.size());
            Geo::Point3<ScalarType> Pos0 = RefinedTargetVertPos[VIdx0];
            Geo::Point3<ScalarType> Pos1 = RefinedTargetVertPos[VIdx1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
            if (RefinedEPos.count(KeyE) == 0)
                continue;
            DevelopableEdges.push_back(std::pair<int, int>(std::min(VIdx0, VIdx1), std::max(VIdx0, VIdx1)));
        }
    }
    std::sort(DevelopableEdges.begin(), DevelopableEdges.end());
    auto last = std::unique(DevelopableEdges.begin(), DevelopableEdges.end());
    DevelopableEdges.erase(last, DevelopableEdges.end());

    // map the bending constraints to the global one
    //     std::map<Geo::Point3<ScalarType>, int> PosToIds;
    //     for (size_t i=0;i<RefinedTargetVertPos.size();i++)
    //         PosToIds[RefinedTargetVertPos[i]]=i;

    //    //for (size_t c=0;c<SubMeshBendConstrEdges.size();c++)
    //    for (size_t c=0;c<1;c++)
    //        for (size_t i=0;i<SubMeshBendConstrEdges[c].size();i++)
    //        {
    //            BendingConstrType NewConstr=SubMeshBendConstrEdges[c][i];
    //            std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > PosE[3];
    //            PosE[0].first=SubMeshesVertPos3D[c][NewConstr.E[0].first];
    //            PosE[0].second=SubMeshesVertPos3D[c][NewConstr.E[0].second];
    //            PosE[1].first=SubMeshesVertPos3D[c][NewConstr.E[1].first];
    //            PosE[1].second=SubMeshesVertPos3D[c][NewConstr.E[1].second];
    //            PosE[2].first=SubMeshesVertPos3D[c][NewConstr.E[2].first];
    //            PosE[2].second=SubMeshesVertPos3D[c][NewConstr.E[2].second];

    //            assert(PosToIds.count(PosE[0].first)>0);
    //            assert(PosToIds.count(PosE[0].second)>0);
    //            assert(PosToIds.count(PosE[1].first)>0);
    //            assert(PosToIds.count(PosE[1].second)>0);
    //            assert(PosToIds.count(PosE[2].first)>0);
    //            assert(PosToIds.count(PosE[2].second)>0);

    //            NewConstr.E[0].first=PosToIds[PosE[0].first];
    //            NewConstr.E[0].second=PosToIds[PosE[0].second];
    //            NewConstr.E[1].first=PosToIds[PosE[1].first];
    //            NewConstr.E[1].second=PosToIds[PosE[1].second];
    //            NewConstr.E[2].first=PosToIds[PosE[2].first];
    //            NewConstr.E[2].second=PosToIds[PosE[2].second];
    //            BendConstrEdges.push_back(NewConstr);
    //        }

    int CurrV = 0;
    for (size_t c = 0; c < SubMeshBendConstrEdges.size(); c++)
    {
        for (size_t i = 0; i < SubMeshBendConstrEdges[c].size(); i++)
        {
            BendingConstrType NewConstr = SubMeshBendConstrEdges[c][i];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> PosE[3];
            NewConstr.E[0].first += CurrV;
            NewConstr.E[0].second += CurrV;
            NewConstr.E[1].first += CurrV;
            NewConstr.E[1].second += CurrV;
            NewConstr.E[2].first += CurrV;
            NewConstr.E[2].second += CurrV;
            // NewConstr.Print();
            //             assert(PosToIds.count(PosE[0].first)>0);
            //             assert(PosToIds.count(PosE[0].second)>0);
            //             assert(PosToIds.count(PosE[1].first)>0);
            //             assert(PosToIds.count(PosE[1].second)>0);
            //             assert(PosToIds.count(PosE[2].first)>0);
            //             assert(PosToIds.count(PosE[2].second)>0);

            //            NewConstr.E[0].first=PosToIds[PosE[0].first];
            //            NewConstr.E[0].second=PosToIds[PosE[0].second];
            //            NewConstr.E[1].first=PosToIds[PosE[1].first];
            //            NewConstr.E[1].second=PosToIds[PosE[1].second];
            //            NewConstr.E[2].first=PosToIds[PosE[2].first];
            //            NewConstr.E[2].second=PosToIds[PosE[2].second];
            BendConstrEdges.push_back(NewConstr);
        }
        CurrV += SubMeshesVertPos3D[c].size();
    }
    UpdateNormalMesh();
}

void RemeshWithRuling()
{

    // std::vector<Geo::Point3<ScalarType > > RemeshVert;
    // std::vector<std::vector<int> > RemeshFaces;
    // std::vector<Geo::Point3<ScalarType > > NewNormals;
    // DevelopableRemesh<ScalarType>::RemeshWithRuling(RefinedSolvedVertPos,
    //                                                 RefinedConnectivityTriMesh,
    //                                                 DevelopableEdges,
    //                                                 RemeshVert,
    //                                                 RemeshFaces,
    //                                                 NewNormals);
}

// void OptimizeStep()
//{
//     //    DevApprox.OptimizationStep(false,false);
//     //    UpdateSolvedMeshFromQuad();
//     //    //ParametrizePatches();
//     //    //then parametrize
//     //    HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(SolvedVertPos,
//     //                                                                            ConnectivityMesh,
//     //                                                                            SolvedVertPosUV);
//     //    SolvedMeshBoxUV.Init(SolvedVertPosUV);
// }

void Optimize()
{

    std::cout << "Making Consistent" << std::endl;

    DevelopablePatch<ScalarType>::MakeConsistentAlongEdges(RefinedTargetVertPos, RefinedConnectivityTriMesh);
    RefinedSolvedVertPos = RefinedTargetVertPos;
    //    WriteOBJ("test_ref.obj",RefinedSolvedVertPos,RefinedConnectivityTriMesh);

    std::cout << "Initializing Constraints" << std::endl;
    // DevApprox.WeightBorderSmooth=4;
    // DevApprox.WeightSideAnchor=0;
    // DevApprox.BendingWeight=40;
    // //DevApprox.WeightSeamConstr=0;
    // DevApprox.WeightFixedConstr=0;
    // DevApprox.LaplacianWeight=1;
    // DevApprox.PoximityWeight=1;
    // DevApprox.DevelWeight=0;
    //    WeightFixedConstr=10;
    // std::vector<Geo::Point3<ScalarType> > AnchorPos;
    // GetAnchorPos(PatchM,AnchorPos);
    // PatchM.GetAllSidePos(AnchorPos);
    std::vector<Geo::Point3<ScalarType>> AnchorPos;
    DevApprox.Init(FixedPos, AnchorPos, BoundIdx, TargetP);

    std::cout << "solving" << std::endl;
    DevApprox.Solve();

    std::cout << "transferring" << std::endl;

    TrasferDeformationFromRefined();

    std::cout << "updating norma" << std::endl;
    Geo::getFFAdjacency(RefinedConnectivityTriMesh, NextFTriRefM, NextETriRefM);
    UpdateNormalMesh();
    std::cout << "done" << std::endl;

    DrawCrossField = false;
    DrawSingularities = false;
    // currMeshItem=1;
    DrawSolvedForm = true;
    DrawTargetForm = false;
    DrawUV = false;
    //    UpdateSolvedMeshFromQuad();
    //    //ParametrizePatches();
    //    //then parametrize
    //    HasUVMapping= Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(SolvedVertPos,
    //                                                                            ConnectivityMesh,
    //                                                                            SolvedVertPosUV);
    //    SolvedMeshBoxUV.Init(SolvedVertPosUV);
}

void FinalSmooth()
{
    DevApprox.FinalReproject();
    TrasferDeformationFromRefined();

    std::cout << "updating norma" << std::endl;
    Geo::getFFAdjacency(RefinedConnectivityTriMesh, NextFTriRefM, NextETriRefM);
    UpdateNormalMesh();
    std::cout << "done" << std::endl;
}

// void UpdateDevStrategy()
//{
//     DevelopableEdges
// }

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

void DrawDevelopableConstraints3D()
{
    if (curr_comp == -1)
    {
        if (DrawSolvedForm)
        {
            GLDraw::GLDrawEdges<ScalarType>(RefinedSolvedVertPos,
                                            DevelopableEdges,
                                            10, Geo::Point3<ScalarType>(0, 0, 1));
        }
        if (DrawTargetForm)
        {
            GLDraw::GLDrawEdges<ScalarType>(RefinedTargetVertPos,
                                            DevelopableEdges,
                                            10, Geo::Point3<ScalarType>(0, 0, 1));
        }
    }
    else
    {

        GLDraw::GLDrawEdges<ScalarType>(SubMeshesVertPos3D[curr_comp],
                                        SubMeshDevelopableEdges[curr_comp],
                                        10, Geo::Point3<ScalarType>(0, 0, 1));
    }
}

void DrawDevelopableConstraintsUV()
{
    if (curr_comp == -1)
    {
        if (DrawSolvedForm)
        {
            GLDraw::GLDrawEdges<ScalarType>(RefinedSolvedVertPosUV,
                                            DevelopableEdges,
                                            10, Geo::Point3<ScalarType>(1, 1, 0));
        }
        if (DrawTargetForm)
        {
            GLDraw::GLDrawEdges<ScalarType>(RefinedTargetVertPosUV,
                                            DevelopableEdges,
                                            10, Geo::Point3<ScalarType>(1, 1, 0));
        }
    }
    else
    {
        GLDraw::GLDrawEdges<ScalarType>(SubMeshVertPosUV[curr_comp],
                                        SubMeshDevelopableEdges[curr_comp],
                                        10, Geo::Point3<ScalarType>(1, 1, 0));
    }
}

void DrawBendingConstraintsUV()
{
    // std::cout<<"Size:"<<BendConstrEdges.size()<<std::endl;

    for (size_t i = 0; i < BendConstrEdges.size(); i++)
    {
        std::vector<Geo::Point2<ScalarType>> UV;
        UV.resize(3);
        // BendConstrEdges[i].Print();
        UV[0] = BendConstrEdges[i].InterpP(RefinedTargetVertPosUV, 0);
        UV[1] = BendConstrEdges[i].InterpP(RefinedTargetVertPosUV, 1);
        UV[2] = BendConstrEdges[i].InterpP(RefinedTargetVertPosUV, 2);

        GLDraw::GLDrawPolyline<ScalarType>(UV, Geo::Point3<ScalarType>(0, 1, 1), 10);
    }
}

void DrawBendingConstraints3D()
{
    // std::cout<<"Size:"<<BendConstrEdges.size()<<std::endl;
    for (size_t i = 0; i < BendConstrEdges.size(); i++)
    {
        std::vector<Geo::Point3<ScalarType>> PolyPos;
        PolyPos.resize(3);
        // BendConstrEdges[i].Print();
        if (DrawSolvedForm)
        {
            PolyPos[0] = BendConstrEdges[i].InterpP(RefinedSolvedVertPos, 0);
            PolyPos[1] = BendConstrEdges[i].InterpP(RefinedSolvedVertPos, 1);
            PolyPos[2] = BendConstrEdges[i].InterpP(RefinedSolvedVertPos, 2);
        }
        if (DrawTargetForm)
        {
            PolyPos[0] = BendConstrEdges[i].InterpP(RefinedTargetVertPos, 0);
            PolyPos[1] = BendConstrEdges[i].InterpP(RefinedTargetVertPos, 1);
            PolyPos[2] = BendConstrEdges[i].InterpP(RefinedTargetVertPos, 2);
        }

        GLDraw::GLDrawPolyline<ScalarType>(PolyPos, Geo::Point3<ScalarType>(0, 1, 1), 10);
    }
}

void UpdateSolveStrategy()
{
    //    switch(CurrMetSel)
    //    {

    //    case 0:
    //        DevApprox.SType=DevelopableApproximation<ScalarType>::STNearest;
    //        break;
    //    case 1:
    //        DevApprox.SType=DevelopableApproximation<ScalarType>::STLaplacian;
    //        break;
    //    default: assert(0);
    //        // code block
    //    }
}

// void UpdateWStrategy()
//{
//     //    switch(CurrWSel)
//     //    {
//     //    case 0:
//     //        DevApprox.WTMode=DevelopableApproximation<ScalarType>::WTUniform;
//     //        break;
//     //    case 1:
//     //        DevApprox.WTMode=DevelopableApproximation<ScalarType>::WTCotangentTarget;
//     //        break;
//     //    default: assert(0);
//     //        // code block
//     //    }
// }

// void SplitByPaths()
//{
//     std::cout<<"Splitting in connected Components"<<std::endl;
//     Geo::getFFAdjacency(ConnectivityMesh, NextF,NextE);
//     SplitMeshFromEdges<ScalarType>(SolvedVertPos,ConnectivityMesh,NextF,NextE,MotorcycleEdges);
//     TargetVertPos=SolvedVertPos;

//    UpdateNormalMesh();

//    Geo::getFFAdjacency(ConnectivityMesh, NextF,NextE);
//    FFConnectedComponenent(ConnectivityMesh,NextF,NextE,CComponents);

//    has_split_patch=true;
//    DrawMotorCycle=false;
//    UpdateColorMesh();
//}

// bool LoadMotorcycle_edges(bool writeInfo=true)
//{
//     if (writeInfo)
//         std::cout<<"Loading:"<<PathMotorcycle.c_str()<<std::endl;
//     std::ifstream fin(PathMotorcycle.c_str());
//     if(!fin) return false;

//    std::string str;

//    MotorcycleEdges.clear();

//    while (!fin.eof())
//    {
//        std::string str;
//        fin>>str;
//        if (str==std::string("e"))
//        {
//            int V0,V1;
//            fin>>V0;
//            fin>>V1;
//            V0--;
//            V1--;
//            std::pair<int,int> Entry(std::min(V0,V1),std::max(V0,V1));
//            MotorcycleEdges.push_back(Entry);
//        }
//    }
//    if (writeInfo)
//    {
//        std::cout<<"Read:"<<MotorcycleEdges.size()<<" motorcycle edges"<<std::endl;
//    }
//    fin.close();
//    return true;
//}

// void InitTriangleMeshFormQuad()
//{
//     bool isQuad=IsAllQuad(ConnectivityMesh);
//     bool isTris=IsAllTris(ConnectivityMesh);

//    if (isTris)return;
//    assert(isQuad);

//    //split the quad into tris
//    std::cout<<"Splitting into Tris "<<std::endl;
//    std::vector<std::vector<int> > FaceTris;
//    SplitQuadIntoTris(TargetVertPos,ConnectivityMesh,FaceTris);
//    ConnectivityMesh=FaceTris;
//    UpdateNormalMesh();
//    UpdateColorMesh();
//    has_triangle_mesh=true;
//}

// void LoadMesh()
//{
//     std::cout<<"Loading "<<PathTargetMesh.c_str()<<std::endl;
//     std::vector<std::vector<int> > ConnectivityTarget;
//     std::vector<std::vector<int> > ConnectivityRest;
//     bool loadedTargMesh=LoadOBJ(PathTargetMesh,TargetVertPos,ConnectivityMesh,true);
//     if (!loadedTargMesh)
//     {
//         std::cout<<"ERROR:Target Mesh not loaded"<<std::endl;
//         exit(0);
//     }

//    bool isQuad=IsAllQuad(ConnectivityMesh);
//    bool isTris=IsAllTris(ConnectivityMesh);
//    if (!(isQuad || isTris))
//    {
//        std::cout<<"ERROR:input mesh shold be quad or tris"<<std::endl;
//        exit(0);
//    }

//    if (isTris)
//        has_triangle_mesh=true;
//    else
//        has_triangle_mesh=false;

//    SolvedVertPos=TargetVertPos;

//    TargetMeshBox.Init(TargetVertPos);
//    SolvedMeshBox=TargetMeshBox;

//    UpdateNormalMesh();
//}

void LoadMesh()
{
    std::cout << "Loading " << PathTargetMesh.c_str() << std::endl;
    std::vector<std::vector<int>> ConnectivityTarget;
    std::vector<std::vector<int>> ConnectivityRest;
    bool loadedTargMesh = LoadOBJ(PathTargetMesh, TargetVertPos, ConnectivityTriMesh, true);
    if (!loadedTargMesh)
    {
        std::cout << "ERROR:Target Mesh not loaded" << std::endl;
        exit(0);
    }

    //    bool isQuad=IsAllQuad(ConnectivityMesh);
    //    bool isTris=IsAllTris(ConnectivityMesh);
    //    if (!(isQuad || isTris))
    //    {
    //        std::cout<<"ERROR:input mesh shold be quad or tris"<<std::endl;
    //        exit(0);
    //    }

    //    if (isTris)
    //        has_triangle_mesh=true;
    //    else
    //        has_triangle_mesh=false;

    SolvedVertPos = TargetVertPos;

    TriMeshBox.Init(TargetVertPos);

    UpdateNormalMesh();

    Geo::getFFAdjacency(ConnectivityTriMesh, NextFTriM, NextETriM);
}

void LoadField()
{
    // std::cout<<"Loading Field"<<path.c_str()<<std::endl;
    bool load_field = ReadField(TargetVertPos, ConnectivityTriMesh, PathField, VertCurv, FaceCurv);
    if (!load_field)
    {
        std::cout << "ERROR:Curvature field not loaded" << std::endl;
        exit(0);
    }
    if (VertCurv.size() == 0)
    {
        SetVertCrossFromFace(TargetVertPos, ConnectivityTriMesh, TargetVertNormal, FaceCurv, VertCurv);
        InitCrossFieldQualityAsAnisotropy<ScalarType>(VertCurv);
    }
    if (FaceCurv.size() == 0)
    {
        SetFaceCrossVectorFromVert(ConnectivityTriMesh, TargetFaceNormals, VertCurv, FaceCurv);
        InitCrossFieldQualityAsAnisotropy<ScalarType>(FaceCurv);
    }

    std::cout << "Loaded Field" << std::endl;
    DrawCrossField = true;
    DrawSingularities = true;

    Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCross, maxQCross);
    GetFaceSingularities(FaceCurv, TargetVertPos, ConnectivityTriMesh,
                         NextFTriM, NextETriM, SingIndex, SingValue);

    // UpdateVisualCross();
}

void LoadPatchFile(bool writeInfo = true)
{
    if (writeInfo)
        std::cout << "Loading:" << PathLayout.c_str() << std::endl;
    std::ifstream fin(PathLayout.c_str());
    if (!fin)
    {
        std::cout << "ERROR:Patch layout file not loaded" << std::endl;
        exit(0);
    }
    std::string str;

    std::vector<std::pair<int, int>> PatchEdges;

    std::set<Geo::Point3<ScalarType>> PatchCornersSet;

    while (!fin.eof())
    {
        std::string str;
        fin >> str;

        if (str == std::string("e"))
        {
            int V0, V1;
            fin >> V0;
            fin >> V1;
            //            V0--;
            //            V1--;
            std::pair<int, int> Entry(std::min(V0, V1), std::max(V0, V1));
            PatchEdges.push_back(Entry);
        }
        if (str == std::string("c"))
        {
            int VCorn;
            fin >> VCorn;
            assert(VCorn >= 0);
            assert(VCorn < TargetVertPos.size());
            PatchCornersSet.insert(TargetVertPos[VCorn]);
        }
    }
    if (writeInfo)
    {
        std::cout << "Read:" << PatchEdges.size() << " motorcycle edges" << std::endl;
    }

    std::sort(PatchCorners.begin(), PatchCorners.end());
    auto last = std::unique(PatchCorners.begin(), PatchCorners.end());
    PatchCorners.erase(last, PatchCorners.end());

    // then split the mesh
    Geo::getFFAdjacency(ConnectivityTriMesh, NextFTriM, NextETriM);
    SplitMeshFromEdges<ScalarType>(SolvedVertPos, ConnectivityTriMesh,
                                   NextFTriM, NextETriM, PatchEdges);
    TargetVertPos = SolvedVertPos;

    PatchCorners.clear();
    for (size_t i = 0; i < TargetVertPos.size(); i++)
    {
        if (PatchCornersSet.count(TargetVertPos[i]) > 0)
            PatchCorners.push_back(i);
    }

    // update normals
    UpdateNormalMesh();

    // update connected components
    Geo::getFFAdjacency(ConnectivityTriMesh, NextFTriM, NextETriM);
    FFConnectedComponenent(ConnectivityTriMesh, NextFTriM, NextETriM, CComponents);

    DrawBoundaries = true;
    UpdateColorMesh();

    fin.close();
}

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

static void glfw_error_callback(int error, const char *description)
{
    fprintf(stderr, "Glfw Error %d: %s\n", error, description);
}

static void cursor_position_callback(GLFWwindow *window, double xpos, double ypos)
{
    if (ImGui::GetIO().WantCaptureMouse)
        return;

    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    float xscale, yscale;
    glfwGetWindowContentScale(window, &xscale, &yscale);
    xpos *= xscale;
    ypos *= yscale;
    ypos = (display_h)-ypos;

    if (!DrawUV)
        trackball.MouseMove((int)xpos, (int)ypos);
    else
        trackballUV.MouseMove((int)xpos, (int)ypos);
}

void mouse_button_callback(GLFWwindow *window, int button, int action, int mods)
{
    (void)mods;

    if (ImGui::GetIO().WantCaptureMouse)
        return;

    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    float xscale, yscale;
    glfwGetWindowContentScale(window, &xscale, &yscale);
    double xpos, ypos;
    glfwGetCursorPos(window, &xpos, &ypos);
    xpos *= xscale;
    ypos *= yscale;
    ypos = (display_h)-ypos;

    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
    {
        if (!DrawUV)
            trackball.MouseDown((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
        else
        {
            trackballUV.ButtonDown(UI::OrbitBall::KEY_CTRL);
            trackballUV.MouseDown((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
        }
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
    {
        if (!DrawUV)
            trackball.MouseUp((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
        else
        {
            trackballUV.ButtonUp(UI::OrbitBall::KEY_CTRL);
            trackballUV.MouseUp((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
        }
    }
}

void scroll_callback(GLFWwindow *window, double xoffset, double yoffset)
{
    (void)window;
    (void)xoffset;

    if (!DrawUV)
        trackball.MouseWheel(yoffset);
    else
        trackballUV.MouseWheel(yoffset);
}

void key_callback(GLFWwindow *window, int key, int scancode, int action, int mods)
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
        // std::cout<<"Error Initializing GLFW"<<std::endl;
        exit(0);
    }
    // return 1;

    window = glfwCreateWindow(1280, 720, "Dear ImGui GLFW+OpenGL2 example", NULL, NULL);
    // if (window == NULL)
    //     return 1;
    if (window == NULL)
    {
        // std::cout<<"Error Initializing GLFW Window"<<std::endl;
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
    ImGuiIO &io = ImGui::GetIO();
    (void)io;
    // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls

    // Setup Dear ImGui style
    ImGui::StyleColorsClassic();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL2_Init();
}

void BatchProcess()
{
    //    SolvedVertPos=TargetVertPos;
    //    SolvedVertPosUV=RestVertPosUV;

    //    SolvedVertPosQuad=TargetVertPosQuad;
    //    SolvedVertPosUVQuad=RestVertPosUVQuad;

    //    if (!has_triangle_mesh)
    //        InitTriangleMeshFormQuad();

    //    if (!has_split_patch)
    //        SplitByPaths();

    //    if (!has_cross_field)
    //        InitCrossField();

    //    if (!HasUVMapping)
    //        ParametrizePatches();

    //    if (!HasQuadMesh)
    //    {
    //        Quadrangulate();
    //        currMeshItem=1;
    //    }

    //    if (!HasDevInitialized)
    //    {
    //        DevApprox.Init();
    //        currShapeItem=0;
    //        HasDevInitialized=true;
    //    }

    //    DevApprox.InitBestDevelopableDirection();
    //    OptimizeStep();
    //    currMeshItem=0;
    //    currShapeItem=0;
    //    DrawUV=false;
    //    DrawCrossField=false;
}

void TestIte()
{
    TargetVertPos0 = TargetVertPos;

    for (size_t i = 0; i < 10; i++)
    {
        // ParametrizePatches();
        // PrepareSubMeshes();
        // RefineDevelopability();
        Optimize();
        ExtractMeshBoundary();
        // MatchBoundary();
    }
}

void SetRenderBar()
{
    ImGui::Begin("Developable Approximation", NULL, ImGuiWindowFlags_AlwaysAutoResize);
    if (ImGui::Button("BATCH PROCESS"))
    {
        //        if (has_triangle_mesh && has_split_patch)
        //        {
        ParametrizePatches();
        PrepareSubMeshes();
        RefineDevelopability();
        Optimize();
        FinalSmooth();
        currMeshItem = 1;
        // DrawUV=true;
        // }
    }
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1, 0, 1, 1), "DRAW");

    ImGui::Checkbox("RestShape", &DrawUV);
    if (!HasUVMapping)
        DrawUV = false;

    ImGui::SetNextItemWidth(150.0f);
    static const char *itemsDraw[] = {"Input Mesh",
                                      "Refined Mesh",
                                      "Input and Refined"};
    ImGui::Combo("Draw", &currMeshItem, itemsDraw, IM_ARRAYSIZE(itemsDraw));
    if (currMeshItem == 0)
    {
        DrawInputMesh = true;
        DrawRefinedMesh = false;
    }
    if (currMeshItem == 1)
    {
        DrawInputMesh = false;
        DrawRefinedMesh = true;
    }
    if (currMeshItem == 2)
    {
        DrawInputMesh = true;
        DrawRefinedMesh = true;
    }

    static const char *itemsShape[] = {"Solved Shape",
                                       "Target Shape",
                                       "Solved and Target"};
    ImGui::Combo("Shape", &currShapeItem, itemsShape, IM_ARRAYSIZE(itemsShape));
    if (currShapeItem == 0)
    {
        DrawSolvedForm = true;
        DrawTargetForm = false;
    }
    if (currShapeItem == 1)
    {
        DrawSolvedForm = false;
        DrawTargetForm = true;
    }
    if (currShapeItem == 2)
    {
        DrawSolvedForm = true;
        DrawTargetForm = true;
    }

    ImGui::Checkbox("Draw Mesh", &DrawMesh);
    ImGui::Checkbox("Draw Edge Mesh Target", &DrawEdgeMeshSolved);
    ImGui::Checkbox("Draw Edge Mesh Solved", &DrawEdgeMeshTarget);
    ImGui::Checkbox("Draw Contraints", &DrawConstraints);
    ImGui::Checkbox("Show Field", &DrawCrossField);

    ImGui::InputInt("Group", &CurrG);

    if (SubMeshesVertPos3D.size() > 0)
    {
        ImGui::InputInt("Curr Component", &curr_comp);

        if (curr_comp >= (int)SubMeshesVertPos3D.size())
            curr_comp = SubMeshesVertPos3D.size() - 1;

        if (curr_comp < -1)
            curr_comp = -1;
    }

    //    ImGui::SliderInt("Integer Slider Label", &CurrKernelVisualCross, 0, 2);
    //    if ((DrawCrossField)&&(CurrKernelVisualCross!=OldCurrKernelVisualCross))
    //    {
    //        OldCurrKernelVisualCross=CurrKernelVisualCross;
    //        UpdateVisualCross();
    //    }

    ImGui::Separator();
    ImGui::TextColored(ImVec4(1, 0, 1, 1), "PATCHES");

    //    if (ImGui::Button("Split Into Triangles"))
    //    {
    //        if (!has_triangle_mesh)
    //            InitTriangleMeshFormQuad();
    //    }

    //    if (ImGui::Button("Split By Motorcycle"))
    //    {
    //        if (!has_split_patch)
    //            SplitByPaths();
    //    }

    //    if (ImGui::Button("InitField"))
    //    {
    //        if (has_triangle_mesh && has_split_patch)
    //        {
    //            InitCrossField();
    //            DrawCrossField=true;
    //        }
    //    }

    static const char *itemsPar[] = {"ARAP",
                                     "Conformal",
                                     "Poisson",
                                     "Tutte"};

    ImGui::SetNextItemWidth(100.0f);
    ImGui::Combo("UV Type", &ParamType, itemsPar, IM_ARRAYSIZE(itemsPar));
    if (ParamType == 0)
    {

        ImGui::SameLine();
        ImGui::SetNextItemWidth(80.0f);
        ImGui::InputInt("Arap Steps", &MaxArapSteps, 0);
    }
    if (ImGui::Button("Parametrize"))
    {
        //        if (has_triangle_mesh && has_split_patch)
        //        {
        ParametrizePatches();
        DrawUV = true;
        //}
    }

    if (ImGui::Button("Prepare Submeshes"))
    {
        PrepareSubMeshes();
    }
    // if (ImGui::Button("Test AlignB"))
    // {
    //     TestAlign();
    // }
    // if (ImGui::Button("Test BorderRul"))
    // {
    //     TestBorderRul();
    // }
    ImGui::InputInt("Sample Mode", &SamplMethod);
    if (ImGui::Button("Test Segment"))
    {
        TestSegments();
    }
    if (ImGui::Button("Refine Developability"))
    {
        if (HasUVMapping)
        {
            RefineDevelopability();
            //            currMeshItem=1;
            //            DrawUV=false;
        }
    }
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1, 0, 1, 1), "OPTIMIZE");

    ImGui::SetNextItemWidth(80.0f);
    float val0 = DevApprox.ProximityWeight;
    ImGui::InputFloat("Proximity", &val0);
    DevApprox.ProximityWeight = val0;
    // ImGui::InputDouble("Proximity", &DevApprox.ProximityWeight);//,0.01f, 1.0f, "%.2f");

    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    int ChoicevVert = 2;
    if (DevApprox.ProximityVert == DevelopableApproximation<ScalarType>::VTInternal)
        ChoicevVert = 0;
    if (DevApprox.ProximityVert == DevelopableApproximation<ScalarType>::VTRuling)
        ChoicevVert = 1;
    static const char *VertProxPar[] = {"Internal",
                                        "Ruling",
                                        "All"};
    ImGui::Combo("Prox VType", &ChoicevVert, VertProxPar, IM_ARRAYSIZE(VertProxPar));

    if (ChoicevVert == 0)
        DevApprox.ProximityVert = DevelopableApproximation<ScalarType>::VTInternal;
    if (ChoicevVert == 1)
        DevApprox.ProximityVert = DevelopableApproximation<ScalarType>::VTRuling;
    if (ChoicevVert == 2)
        DevApprox.ProximityVert = DevelopableApproximation<ScalarType>::VTAll;

    ImGui::SetNextItemWidth(80.0f);
    float val1 = DevApprox.LaplacianWeight;
    ImGui::InputFloat("Laplacian", &val1);
    DevApprox.LaplacianWeight = val1;

    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    ChoicevVert = 2;
    if (DevApprox.LaplacianVert == DevelopableApproximation<ScalarType>::VTInternal)
        ChoicevVert = 0;
    if (DevApprox.LaplacianVert == DevelopableApproximation<ScalarType>::VTRuling)
        ChoicevVert = 1;
    static const char *VertLapPar[] = {"Internal",
                                       "Ruling",
                                       "All"};
    ImGui::Combo("Laplacian VType", &ChoicevVert, VertLapPar, IM_ARRAYSIZE(VertLapPar));

    if (ChoicevVert == 0)
        DevApprox.LaplacianVert = DevelopableApproximation<ScalarType>::VTInternal;
    if (ChoicevVert == 1)
        DevApprox.LaplacianVert = DevelopableApproximation<ScalarType>::VTRuling;
    if (ChoicevVert == 2)
        DevApprox.LaplacianVert = DevelopableApproximation<ScalarType>::VTAll;

    float val2 = DevApprox.DevelWeight;
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("Developability", &val2);
    DevApprox.DevelWeight = val2;

    float val3 = DevApprox.WeightSeamConstr;
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("Seams", &val3);
    DevApprox.WeightSeamConstr = val3;

    float val4 = DevApprox.WeightFixedConstr;
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("Corners", &val4);
    DevApprox.WeightFixedConstr = val4;

    float val5 = DevApprox.WeightSideAnchor;
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("Anchor", &val5);
    DevApprox.WeightSideAnchor = val5;

    float val6 = DevApprox.WeightBorderSmooth;
    ImGui::SetNextItemWidth(80.0f);
    ;
    ImGui::InputFloat("Border Smooth", &val6);
    DevApprox.WeightBorderSmooth = val6;
    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    ImGui::Checkbox("Bilaplacian", &DevApprox.BilaplacianBorder);

    float val7 = DevApprox.BendingSmoothWeight;
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("Bending Smooth", &val7);
    DevApprox.BendingSmoothWeight = val7;
    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    ImGui::Checkbox("Adaptive Bend", &DevApprox.AdaptiveBend);

    if (ImGui::Button("Test Iteration"))
    {
        TestIte();
    }

    if (ImGui::Button("Optimize Developability"))
    {
        Optimize();
        currMeshItem = 1;
    }
    if (ImGui::Button("Final Smooth"))
        FinalSmooth();

    if (ImGui::Button("Extract Boundary"))
        ExtractMeshBoundary();

    if (ImGui::Button("Match Boundary"))
    {
        MatchBoundary();
        // std::vector<Geo::Point3<ScalarType>> DeformedMeshPos;
        // BoundaryDeformer<ScalarType>::MatchBoundary(EdgePosTarget, EdgePosSolved, TargetVertPos, ConnectivityTriMesh, DeformedMeshPos);
        // TargetVertPos = DeformedMeshPos;
        // SolvedVertPos = TargetVertPos;
        // Geo::ComputeNormals(TargetVertPos, ConnectivityTriMesh, TargetFaceNormals, TargetVertNormal);
    }
    //    static const char* itemsStategy[] = { "Nearest",
    //                                          "Laplacian"};
    //    ImGui::Combo("Solving Type", &CurrMetSel, itemsStategy, IM_ARRAYSIZE(itemsStategy));
    //    UpdateSolveStrategy();

    //    ImGui::Checkbox("Rotation Invariant", &DevApprox.RotationCorrection);

    //    if (ImGui::Button("Init"))
    //    {
    //        if (HasQuadMesh)
    //        {
    //            DevApprox.Init();
    //            DrawCrossField=false;
    //            currShapeItem=0;
    //            HasDevInitialized=true;
    //        }
    //    }

    //    if (ImGui::Button("Find Best Dir"))
    //    {
    //        if (HasDevInitialized)
    //        {
    //            DevApprox.InitBestDevelopableDirection();
    //        }
    //    }

    //    if (ImGui::Button("Optimize"))
    //    {
    //        if (HasDevInitialized)
    //        {
    //            OptimizeStep();
    //            currMeshItem=0;
    //            currShapeItem=0;
    //        }
    //    }
    //    ImGui::Separator();
    //    ImGui::TextColored(ImVec4(1, 0, 1, 1), "OPTIMIZE");
    //    if (ImGui::Button("Batch Process"))
    //        BatchProcess();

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

    ImGui::End();
}

void GLTriDrawMesh3D()
{

    // GLDraw::TypeRendMesh TRM=GLDraw::TRTriangle;
    //     if (!has_triangle_mesh)
    //         TRM=GLDraw::TrQuad;

    GLDraw::glColor(Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
    if (curr_comp == -1)
    {
        if (DrawSolvedForm)
        {
            if (DrawInputMesh)
            {
                GLDraw::GLDrawBorders<ScalarType>(SolvedVertPos, ConnectivityTriMesh, NextFTriM, (ScalarType)20);
                GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos, ConnectivityTriMesh,
                                                    SolvedFaceNormals, SolvedVertNormal,
                                                    true, true, true, false, GLDraw::TRTriangle,
                                                    &FaceColorSolved);
            }
            if (DrawRefinedMesh)
            {
                GLDraw::glColor(solved_mesh_color);
                GLDraw::glColor(Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
                GLDraw::GLDrawBorders<ScalarType>(RefinedSolvedVertPos, RefinedConnectivityTriMesh, NextFTriRefM, (ScalarType)20);
                GLDraw::DrawSurfaceMesh<ScalarType>(RefinedSolvedVertPos, RefinedConnectivityTriMesh,
                                                    RefinedSolvedFaceNormals, RefinedSolvedVertNormal,
                                                    true, true, true, false, GLDraw::TRTriangle);
            }
            GLDraw::DrawVertices(SolvedVertPos, PatchCorners);
        }
        if (DrawTargetForm)
        {
            if (DrawInputMesh)
            {
                GLDraw::GLDrawBorders<ScalarType>(TargetVertPos, ConnectivityTriMesh, NextFTriM, (ScalarType)20);
                GLDraw::DrawSurfaceMesh<ScalarType>(TargetVertPos, ConnectivityTriMesh,
                                                    TargetFaceNormals, TargetVertNormal,
                                                    true, true, true, false, GLDraw::TRTriangle,
                                                    &FaceColorTarget);
            }
            if (DrawRefinedMesh)
            {
                GLDraw::glColor(target_mesh_color);
                GLDraw::GLDrawBorders<ScalarType>(RefinedTargetVertPos, RefinedConnectivityTriMesh, NextFTriRefM, (ScalarType)20);
                GLDraw::DrawSurfaceMesh<ScalarType>(RefinedTargetVertPos, RefinedConnectivityTriMesh,
                                                    RefinedTargetFaceNormals, RefinedTargetVertNormal,
                                                    true, true, true, false, GLDraw::TRTriangle);
            }
            GLDraw::DrawVertices(TargetVertPos, PatchCorners);
        }
    }
    else
    {
        std::vector<Geo::Point3<ScalarType>> SubMeshFaceNormals;
        std::vector<Geo::Point3<ScalarType>> SubMeshVertNormal;

        Geo::ComputeNormals(SubMeshesVertPos3D[curr_comp], SubMeshesFaces[curr_comp],
                            SubMeshFaceNormals, SubMeshVertNormal);

        GLDraw::DrawSurfaceMesh<ScalarType>(SubMeshesVertPos3D[curr_comp],
                                            SubMeshesFaces[curr_comp],
                                            SubMeshFaceNormals, SubMeshVertNormal,
                                            true, true, true, false, GLDraw::TRTriangle);
    }
}

// void GLQuadDrawMesh3D()
//{

//    //    if (DrawSolvedForm)
//    //    {
//    //        GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPosQuad,ConnectivityMeshQuad,
//    //                                            SolvedFaceNormalsQuad,SolvedVertNormalQuad,
//    //                                            true,true,true,false,
//    //                                            GLDraw::TrQuad,&FaceColorQuad);
//    //    }
//    //    if (DrawTargetForm)
//    //        GLDraw::DrawSurfaceMesh<ScalarType>(TargetVertPosQuad,ConnectivityMeshQuad,
//    //                                            TargetFaceNormalsQuad,TargetVertNormalQuad,
//    //                                            true,true,true,false,
//    //                                            GLDraw::TrQuad,&FaceColorQuad);
//}

void GLTriDrawMeshUV()
{
    //GLDrawTestSegmentNew();

    GLDrawSegmentGroup();

    GLDraw::TypeRendMesh TRM = GLDraw::TRTriangle;
    //    if (!has_triangle_mesh)
    //        TRM=GLDraw::TrQuad;
    GLDraw::glColor(Geo::Point3<ScalarType>(0.8, 0.8, 0.8));

    if (curr_comp == -1)
    {
        if (DrawSolvedForm)
        {
            if (DrawInputMesh)
            {
                GLDraw::GLDrawBorders<ScalarType>(SolvedVertPosUV, ConnectivityTriMesh, NextFTriM, (ScalarType)8);
                GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUV, ConnectivityTriMesh,
                                               true, true, TRM, &FaceColorSolved);
            }
            if (DrawRefinedMesh)
            {
                // GLDraw::GLDrawBorders<ScalarType>(RefinedSolvedVertPosUV,RefinedConnectivityTriMesh,NextFTriRefM,(ScalarType)20);
                GLDraw::DrawUVMesh<ScalarType>(RefinedSolvedVertPosUV, RefinedConnectivityTriMesh, true, true, TRM);
            }
        }
        if (DrawTargetForm)
        {
            if (DrawInputMesh)
            {
                // GLDraw::GLDrawBorders<ScalarType>(TargetVertPosUV,ConnectivityTriMesh,NextFTriM,(ScalarType)20);
                GLDraw::DrawUVMesh<ScalarType>(TargetVertPosUV, ConnectivityTriMesh,
                                               true, true, TRM, &FaceColorTarget);
            }
            if (DrawRefinedMesh)
            {
                // GLDraw::GLDrawBorders<ScalarType>(RefinedTargetVertPosUV,RefinedConnectivityTriMesh,NextFTriRefM,(ScalarType)20);
                GLDraw::DrawUVMesh<ScalarType>(RefinedTargetVertPosUV, RefinedConnectivityTriMesh, true, true, TRM);
            }
        }
    }
    else
    {
        //        std::vector<Geo::Point3<ScalarType> > SubMeshFaceNormals;
        //        std::vector<Geo::Point3<ScalarType> > SubMeshVertNormal;

        //        Geo::ComputeNormals(SubMeshesVertPos3D[curr_comp],SubMeshesFaces[curr_comp],
        //                            SubMeshFaceNormals,SubMeshVertNormal);
        GLDraw::DrawUVMesh<ScalarType>(SubMeshVertPosUV[curr_comp], SubMeshesFaces[curr_comp],
                                       true, true, TRM);
    }
}

void GLQuadDrawMeshUV()
{

    //    if (DrawSolvedForm)
    //        GLDraw::DrawUVMesh<ScalarType>(SolvedVertPosUVQuad,ConnectivityMeshQuad,
    //                                       true,false,GLDraw::TrQuad,
    //                                       &FaceColorQuad);
    //    if (DrawTargetForm)
    //        GLDraw::DrawUVMesh<ScalarType>(RestVertPosUVQuad,ConnectivityMeshQuad,
    //                                       true,false,GLDraw::TrQuad,
    //                                       &FaceColorQuad);
}

void GLDrawData()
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

    gluPerspective(40, (GLdouble)display_w / (GLdouble)display_h, 0.1, 100);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(0, 0, 3.5f, 0, 0, 0, 0, 1, 0);

    if (!DrawUV)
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

    if (!DrawUV)
    {
        GLDraw::glScale(3 / TriMeshBox.Diag());
        GLDraw::glTranslate(-TriMeshBox.Center());
    }
    else
    {
        GLDraw::glScale(3 / TriMeshBoxUV.Diag());
        GLDraw::glTranslate(-TriMeshBoxUV.Center());
    }

    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glLineWidth(line_thick);
    if (DrawUV)
    {
        if (DrawRefinedMesh)
            GLQuadDrawMeshUV();

        // if (DrawInputMesh)
        if (DrawMesh)
            GLTriDrawMeshUV();

        if (DrawConstraints)
        {
            DrawDevelopableConstraintsUV();
            // DrawBendingConstraintsUV();
        }

        if (DrawCrossField)
        {
            // if (curr_comp == -1)
            // {
            //     ScalarType scaleVal = TriMeshBox.Diag() * (ScalarType)0.02;
            //     // GLDraw::GLDrawCurvatureField(FaceCurvUV,scaleVal);
            //     GLDraw::DrawCrossFields<ScalarType>(FaceCurvUV, scaleVal, maxQCross, minQCross);
            // }
            // else
            for (size_t i = 0; i < SubMeshCrossUV.size(); i++)
            {
                ScalarType scaleVal = TriMeshBox.Diag() * (ScalarType)0.02;
                GLDraw::DrawCrossFields<ScalarType>(SubMeshCrossUV[i], scaleVal, maxQCross, minQCross);
            }
        }

        /*
        for (size_t i=0;i<SampledSeg.size();i++)
        {
            Geo::Segment2<ScalarType> CurrSeg=SampledSeg[i];
            Geo::Point3<ScalarType> P0(CurrSeg.P(0).X,CurrSeg.P(0).Y,0);
            Geo::Point3<ScalarType> P1(CurrSeg.P(1).X,CurrSeg.P(1).Y,0);
            GLDraw::GLDrawSegment<ScalarType>(P0,P1,2);
        }*/
    }
    else
    {

        //        if (DrawRefinedMesh)
        //            GLQuadDrawMesh3D();

        //        if (DrawInputMesh)
        //        {
        if (DrawMesh)
            GLTriDrawMesh3D();

        if (DrawEdgeMeshSolved)
        {
            GLDraw::GLDrawEdges<ScalarType>(EdgePosSolved, EdgesMesh, 5, Geo::Point3<ScalarType>(0, 1, 0));
        }
        if (DrawEdgeMeshTarget)
        {
            GLDraw::GLDrawEdges<ScalarType>(EdgePosTarget, EdgesMesh, 5, Geo::Point3<ScalarType>(0, 0, 1));
        }
        if (DrawConstraints)
        {
            DrawDevelopableConstraints3D();
            // DrawBendingConstraints3D();
        }

        if (DrawCrossField)
        {
            GLDraw::DrawSingularity<ScalarType>(TargetVertPos, SingIndex, SingValue);

            if (curr_comp == -1)
            {
                ScalarType scaleVal = TriMeshBox.Diag() * (ScalarType)0.02;
                GLDraw::DrawCrossFields<ScalarType>(FaceCurv, scaleVal, maxQCross, minQCross);
            }
            else
            {
                ScalarType scaleVal = TriMeshBox.Diag() * (ScalarType)0.02;
                GLDraw::DrawCrossFields<ScalarType>(SubMeshCross3D[curr_comp], scaleVal, maxQCross, minQCross);
            }
        }
    }
    //        if (DrawBoundaries){}
    //            //GLDraw::GLDrawEdges<ScalarType>(TargetVertPos,MotorcycleEdges,10);

    //        if (DrawConstraints)
    //        {
    //            if (DrawSolvedForm)
    //                DevApprox.GLDrawConstraints(CurrPatch,false,false);
    //            if (DrawTargetForm)
    //                DevApprox.GLDrawConstraints(CurrPatch,false,true);
    //        }
    //    }

    glPopAttrib();
}

int main(int argc, char *argv[])
{

    if (argc < 3)
    {
        std::cout << "*** ERROR INPUT ARGUMENTS ***" << std::endl;
        exit(0);
    }
    PathTargetMesh = std::string(argv[1]);
    PathField = std::string(argv[2]);

    LoadMesh();

    LoadField();

    if (argc == 4)
    {
        PathLayout = std::string(argv[3]);
        LoadPatchFile();
        // has_split_patch=false;
        // SplitByPaths();
    } /*
     else
     {
         has_split_patch=true;
     }*/

    UpdateColorMesh();

    InitGLFW_Window();

    InitIMGui();

    trackball.center = Geo::Point3<float>(0, 0, 0);
    trackball.radius = 1;

    trackballUV.center = Geo::Point3<float>(0, 0, 0);
    trackballUV.radius = 1;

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

        GLDrawData();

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
