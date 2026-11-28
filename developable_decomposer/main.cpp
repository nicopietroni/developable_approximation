#include <thread>
#include <mesh_symmetry.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"
#include <GL/glew.h>
#include <UI/orbitball.h>
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <iostream>
#include <stdio.h>
#include <utility>
#include <vector>

#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION
#endif

#include "IO/file_path_functions.h"
#include "IO/io_obj.h"
#include <GLFW/glfw3.h>
#include <GL_functions/GLDrawField.h>
#include <GL_functions/GLDrawGraph.h>
#include <GL_functions/GLDrawMesh.h>
#include <GL_functions/GLDrawPatchData.h>
#include <box3.h>
#include <point3.h>

#include "../developable_include/developability_decomposition_conditions.h"
#include "IO/io_field.h"
#include "svg_exporter.h"
#include "tangent_space_smooth.h"
#include "texture_exporter.h"
#include <Space_Query/point_grid_3D.h>
#include <Space_Query/triangle_grid_3D.h>
#include <chrono>
#include <connectivity.h>
#include <cross_field_functions.h>
#include <field_graph/UV_decomposition_conditions.h>
#include <field_graph/dual_patches.h>
#include <field_graph/graph.h>
#include <field_graph/graph_tracing.h>
#include <field_graph/initialize_graph.h>
#include <field_graph/patch_decomposer.h>
#include <field_graph/patch_managing.h>
#include <field_graph/path_functions.h>
#include <field_graph/path_sampling.h>
#include <field_graph/tracing_interface.h>

#include <mesh_functions.h>
#include <smooth_cross_field.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "./external/stb_image_write.h"

#include "../developable_include/developable_boolean_parts.h"
#include "../developable_include/developable_from_face_patches.h"
#include "../developable_include/developable_statistics.h"
#include <UV_multi_patch_param.h>
#include <chrono>
#include <ctime>
#include <field_graph/mesh_preprocess.h>
#include <field_graph/gaussian_curvature_condition.h>
#include <filesystem>
#include <iomanip>
#include <plane3.h>
#include <smooth_mesh.h>
#include <sstream>
#include <surface_cluster/face_cluster.h>
#include <tangent_space_smooth.h>
// #define STB_TRUETYPE_IMPLEMENTATION
// #include "./external/stb_truetype.h"

// #define DEMO_MODE

#ifdef DEMO_MODE
#define DEV_INTERVAL 0.01
#else
#define DEV_INTERVAL 0.02
#endif

GLFWwindow *window;
std::string PathMesh;
std::string PathField;
std::string ProjectName;
std::string MeshName;

UI::OrbitBall trackball, trackballUV;

ImVec4 clear_color = ImVec4(1.0f, 1.0f, 1.0f, 1.00f);
// ImVec4 mesh_color = ImVec4(0.79f, 0.9f, 0.87f, 1.00f);
float line_thick = 2.f;
int selected_rend_item = 5;

bool DrawInitalPos = false;
bool DrawCandidates = false;
bool ShowUV = false;
bool RestShape = false;

bool DrawSamplesPaths = false;

bool showMesh = true;
bool showCross = true;
bool showSing = true;
bool has_graph = false;
bool has_init_patches = false;
bool DrawTangentNode = false;
bool DrawExitNode = false;
bool DrawCorners = false;
// bool DrawSelectedPaths = true;
bool DrawSelectedPaths = false; // the patch sides are shown instead (Debug)
bool DrawSides = false;
bool showInitialMeshing = false;

bool showCompare = false;

bool showRefined = false;
bool showDevelopableConstraints = false;
bool showRemeshedDevelopable = false;

// what is shown: 0 initial mesh, 1 ruled surface, 2 UV arrangement (the
// show* flags above are set from it every frame, see SetRenderBar)
int ViewMode = 0;
// rulings drawn in the ruled surface and UV views
bool ShowRulings = true;
// field (cross and singularities) in the initial mesh view
// bool ShowField = true;
bool ShowField = false; // off by default
// sides of the patches in the initial mesh view (when decomposed)
// bool ShowPatchSides = true;
bool ShowPatchSides = false; // removed from the Render window
// singularities in the initial mesh view
bool ShowSingularities = false;

// [Win32] Our example includes a copy of glfw3.lib pre-compiled with VS2010 to
// maximize ease of testing and compatibility with old VS compilers. To link
// with VS2010-era libraries, VS2015+ requires linking with
// legacy_stdio_definitions.lib, which we do using this pragma. Your own project
// should not be affected, as you are likely to link with a newer binary of GLFW
// that is adequate for your version of Visual Studio.
#if defined(_MSC_VER) && (_MSC_VER >= 1900) &&                                 \
    !defined(IMGUI_DISABLE_WIN32_FUNCTIONS)
#pragma comment(lib, "legacy_stdio_definitions")
#endif

typedef double ScalarType;
std::vector<Geo::Point3<ScalarType>> EdgeCol;

// MESH DATA
bool loadedMesh = false;
std::vector<Geo::Point3<ScalarType>> OriginalVertPos;
std::vector<std::vector<int>> OriginalConnectivity;
std::vector<Geo::Point3<ScalarType>> VertPos;
std::vector<std::vector<int>> Connectivity;
std::vector<Geo::Point3<ScalarType>> SplitVertPos;
std::vector<std::vector<int>> SplitConnectivity;

std::vector<Geo::Point3<ScalarType>> FaceNormals;
std::vector<Geo::Point3<ScalarType>> VertNormals;
std::vector<std::vector<int>> NextF, NextE;
Geo::Box3<ScalarType> MeshBox;
std::vector<std::pair<int, int>> PatchBoundaries;

// FIELD DATA
std::vector<Field::CrossF<ScalarType>> VertCurv;
std::vector<Field::CrossF<ScalarType>> FaceCurv;
bool has_cross_field = false;
ScalarType minQCrossVert, maxQCrossVert;
std::vector<int> SingIndex, SingValue;

// SOLVED POSITIONS
std::vector<Geo::Point3<ScalarType>> SolvedVertPos;
std::vector<std::vector<int>> SolvedFaces;
std::vector<Geo::Point3<ScalarType>> SolvedFacesColor;
std::vector<std::vector<int>> NextFSolved, NextESolved;
std::vector<Geo::Point3<ScalarType>> FaceNormalsSolved;
std::vector<Geo::Point3<ScalarType>> VertNormalsSolved;

// REFINED MESH
std::vector<std::vector<int>> NextFRefinedSolved, NextERefinedSolved;
std::vector<Geo::Point3<ScalarType>> FaceNormalsRefinedSolved;
std::vector<Geo::Point3<ScalarType>> VertNormalsRefinedSolved;
std::vector<Geo::Point3<ScalarType>> FaceNormalsRefinedTarget;
std::vector<Geo::Point3<ScalarType>> VertNormalsRefinedTarget;
std::vector<Geo::Point3<ScalarType>> RefinedFacesColor;
std::vector<Geo::Point3<ScalarType>> RemeshedFacesColor;
// color of the ruled surface (also used in the UV arrangement):
// 0 uniform, 1 by patch, 2 distance from the original mesh
int RuledCol = 0;
int OldRuledCol = -1;
Geo::Point3<ScalarType> ruled_mesh_color(0.75, 0.88, 0.8);

// REMESHED MESH
// std::vector<std::vector<int> > NextFRefinedSolved,NextERefinedSolved;
std::vector<Geo::Point3<ScalarType>> RemeshedSolvedVertPos;
std::vector<std::vector<int>> RemeshedSolvedFaces;
std::vector<std::vector<int>> NextFRemeshSolved, NextERemeshSolved;
std::vector<Geo::Point3<ScalarType>> FaceNormalsRemeshedSolved;
std::vector<Geo::Point3<ScalarType>> VertNormalsRemeshedSolved;

Geo::TracingGraph<ScalarType> TGraph(Geo::GT_CrossField);

float drift_penalty = 100.f;
float maxAngle = 45.f;
int diffuse_step = 1;
int smooth_steps = 10;
int CurrN = 0;
int OldN = -1;
bool Rotate45 = false;
// std::vector<int> PathN;

Geo::CrossPathSampling<ScalarType> PathSampl(VertPos, Connectivity, TGraph,
                                             VertCurv, SingIndex, SingValue);

std::vector<Geo::Point3<ScalarType>> PathColors;

std::vector<Geo::Point3<ScalarType>> FaceCol;
Geo::PatchManaging<ScalarType> PatchM(VertPos, Connectivity, VertCurv, TGraph,
                                      PathSampl.SelectedPaths);

int CurrCol = 0;
int OldCol = CurrCol;

int DrawMode = 0;

Geo::Point3<ScalarType> mesh_color(0.79, 0.9, 0.87);

Geo::PatchDecomposer<ScalarType> PDeco(PatchM, PathSampl, VertCurv, FaceCurv);

std::vector<Geo::Point3<ScalarType>> SidesMidP;

int failed_trace = 0;
int tested_trace = 0;

bool single_sing_cond = false;
bool match_sing_cond = false;
bool arap_cond = false;
bool developability_cond = true;

int MaxSides = 5;

bool old_single_sing_cond = single_sing_cond;
bool old_match_sing_cond = match_sing_cond;
bool old_developability_cond = developability_cond;

int old_MaxSides = MaxSides;

ScalarType MaxDevErr = 0;
ScalarType OldMaxDevErr = MaxDevErr;

Geo::SingleSingularityCondition<ScalarType> SingleSingCond;
Geo::MathchSingularityCondition<ScalarType> MatchSingCond;
// mandatory topological condition: developable patches must be disks,
// the final removal (remove_unsolved) only checks mandatory conditions
Geo::DiskLikeCondition<ScalarType> DiskCond;
// print number of paths/patches every ProgressEvery added/removed paths
// during the decomposition (<=0 disables it)
int ProgressEvery = 10;
// when removing a path the developability is solved only on the touched
// patches plus LocalUpdateRings rings of neighbours (-1 = whole mesh)
// int LocalUpdateRings = -1;
int LocalUpdateRings = 1;
// GUI: local (rings) or global update of the developability condition
bool LocalSolve = true;
int LocalSolveRings = 1;
// update/check the conditions one at a time when removing a path, stopping at
// the first that fails (same decisions, cheap conditions skip the costly ones)
// // bool EarlyRejectConditions = true;
// bool EarlyRejectConditions = false; // old behaviour, "Early Reject" in the GUI
// (removed: it was a decomposer option, the decomposer is back to the original)
// relax the paths after the decomposition (PathRelaxation): smoother
// boundaries and lower max error, same number of patches
// bool RelaxPaths = false; // old behaviour, -relax or the GUI to enable it
bool RelaxPaths = true; // -norelax or the GUI to disable it
// smoothing steps around each added path (dynamic smoothing)
int DynSmoothSteps = 5;
// optional condition on the total absolute Gaussian curvature of a patch
bool gauss_cond = false;
bool old_gauss_cond = gauss_cond;
float MaxGaussCurv = 90; // degrees
float old_MaxGaussCurv = MaxGaussCurv;
Geo::GaussianCurvatureCondition<ScalarType> GaussCond;
// per patch ARAP stops when converged (relative to the UV bbox),
// 0 = always 100 iterations (old behaviour)
double ArapConvergenceThr = 0;
ScalarType max_uvDist = 0.07;

Geo::UVCondition<ScalarType>::UVType uv_type =
    Geo::UVCondition<ScalarType>::UVArap;
Geo::UVDistortion<ScalarType>::DistType dist_type =
    Geo::UVDistortion<ScalarType>::EdgeDist;
// PDeco.AddCondition(
//     new Geo::UVCondition<ScalarType>(uv_type, dist_type, max_uvDist));
Geo::NumSidesCondition<ScalarType> SideCond;

DevelopabilityCondition<ScalarType> DevCond(SolvedVertPos, VertCurv,
                                            SolvedFaces, FaceCurv);

Geo::UVCondition<ScalarType> ArapCond(uv_type, dist_type, max_uvDist);
bool Do_remove = true;

// int CurrentPatch=-1;

ScalarType opt_ruling_constant = DEV_INTERVAL;
// ScalarType ruling_remove = DEV_INTERVAL;
// ScalarType final_ruling_constant = 0.5;

#ifdef DEMO_MODE
ScalarType final_ruling_constant = 1.0;
#else
ScalarType final_ruling_constant = 0.5;
#endif

// ScalarType ruling_final=DEV_INTERVAL*0.5;

// ScalarType ruling_remove_split = DEV_INTERVAL * 2;

Geo::Plane3<ScalarType> SymmetryPlane;

// bool ShowSymmPlane = false;
bool ShowSymmPlane = true; // drawn only with the symmetry on
bool Symmetrize = false;
bool RemeshRuling = false;

Geo::Box2<ScalarType> TriMeshBoxUV;
std::vector<Geo::Point2<ScalarType>> UVMesh;
std::vector<Geo::Point2<ScalarType>> UVSolvedMesh;
std::vector<Geo::Point2<ScalarType>> UVRefinedMesh;
std::vector<Geo::Point2<ScalarType>> UVSolvedRefinedMesh;
std::vector<Geo::Point2<ScalarType>> UVSolvedRemeshedMesh;
// the rulings in the UV of the remeshed mesh (the one shown with Show UV)
std::vector<Geo::Point2<ScalarType>> RulingUVPos;
std::vector<std::pair<int, int>> RulingUVEdges;

bool HasUVMapping = false;
// bool EtractSVG = true;
bool EtractSVG = false; // the SVG is saved with the button (-svg in batch)
double elapsed_time = 0;
std::string commandLine;

float SmoothVal = 0;

// stuff for Voronoi and VSA Partitioning
// int RulingModeOpt = 0;
int RulingModeOpt = 1; // Border by default
// bending experiments from command line (-1 = keep the condition default)
float OptBendCLI = -1;
int OptAdaptCLI = -1;
int FinAdaptCLI = -1;
int RulingModeFinal = 1;
// int IteOpt = 3;
// int IteOpt = 10; // max iterations (stops before when converged)
// (tested 10: the solution does not converge, every step moves it by
// 0.3-0.5% of the diagonal and the error grows, so 3 as before)
int IteOpt = 3; // max iterations (stops before when converged)
// convergence of the final iterations: max move of the solved vertices
// between two steps, as fraction of the bbox diagonal (<= 0: all the steps)
ScalarType IteConvergenceThr = 0.001;

// #define COMPARE
#ifdef COMPARE
std::string ComparePath(
    "/Users/134750/Desktop/00_GeoProjects/developable_approximation/test_data/"
    "06_SelectedComparison/squirrel_output.obj");
std::vector<Geo::Point3<ScalarType>> ComparePos;
std::vector<std::vector<int>> CompareFaces;
std::vector<std::vector<int>> NextFCompare, NextECompare;
std::vector<Geo::Point3<ScalarType>> FaceNormalsCompare;
std::vector<Geo::Point3<ScalarType>> VertNormalsCompare;
#endif

SvgExporter<ScalarType>::SVGParameters SVGParam;

int DecoposeMethod = 0;

int TargetCl = 20;
int EnergyPerc = -1;
float BorderL = -1;

std::vector<std::vector<int>> ClusterFaces;

ScalarType HausdorffScale = 0.025;
ScalarType DevelMaxV = 0.02;

void ReinitializeData() {
  VertPos = OriginalVertPos;
  Connectivity = OriginalConnectivity;
  SolvedFaces = Connectivity;
  SolvedVertPos = OriginalVertPos;

  Geo::ComputeNormals<ScalarType>(VertPos, Connectivity, FaceNormals,
                                  VertNormals);
  Geo::ComputeNormals<ScalarType>(SolvedVertPos, Connectivity,
                                  VertNormalsSolved, VertNormals);

  Geo::getFFAdjacency(Connectivity, NextF, NextE);

  TGraph.Clear();

  MeshBox.Init(VertPos);

  UVSolvedRefinedMesh.clear();
  UVSolvedRemeshedMesh.clear();

  has_cross_field = false;
  PatchBoundaries.clear();
  VertCurv.clear();
  FaceCurv.clear();

  minQCrossVert = 0;
  maxQCrossVert = 0;
  SingIndex.clear();
  SingValue.clear();

  // REFINED MESH
  DevCond.DData.Clear();
  // also the target of the last global update (previous run)
  DevCond.TargetPos3D.clear();
  DevCond.TargetFeatures3D.clear();
  PatchM.Reset();
  // PathSampl.ClearSampledPaths();
  // PathSampl.SelectedPaths.clear();
  // Reset() is back in CrossPathSampling: clearing only the paths left the
  // parameters changed by the decomposer in the previous run (PType,
  // force_direct, MaxCrossJump, ...) and the results of two consecutive runs
  // were different
  PathSampl.Reset();
  // filled by RemoveSymmetryLineIfPossible: stale indices in the next run
  // (assert in CompactData, crash in release)
  PDeco.FixedPaths.clear();

  NextFRefinedSolved.clear();
  NextERefinedSolved.clear();
  FaceNormalsRefinedSolved.clear();
  VertNormalsRefinedSolved.clear();
  FaceNormalsRefinedTarget.clear();
  VertNormalsRefinedTarget.clear();
  VertNormalsRefinedTarget.clear();
  RefinedFacesColor.clear();
  RemeshedFacesColor.clear();

  // REMESHED MESH
  RemeshedSolvedVertPos.clear();
  RemeshedSolvedFaces.clear();
  NextFRemeshSolved.clear();
  NextERemeshSolved.clear();
  FaceNormalsRemeshedSolved.clear();
  VertNormalsRemeshedSolved.clear();
}

void InitSymmetryPlane() {
  Geo::Point3<ScalarType> Center(0, 0, 0); // MeshBox.Center();
  Geo::Point3<ScalarType> Dir(1, 0, 0);
  SymmetryPlane.Init(Center, Dir);
}

// void ReupdateDevelopFromScratch(bool reUpdpatch);
// returns true if the developable result has been updated
bool ReupdateDevelopFromScratch(bool reUpdpatch);

// true: the symmetry line is removed only where the merged patches satisfy
// the developability (false: old behavior, removed whatever the error)
bool SymmetryCheckDev = true;

void RemoveSymmetryLineIfPossible() {
  std::cout << "Removing Symmetry " << std::endl;
  for (size_t i = 0; i < PathSampl.SelectedPaths.size() - 1; i++)
    PDeco.FixedPaths.insert(i);

  ScalarType OldMaxErr = DevCond.MaxErr;
  // OLD: the symmetry line was removed whatever the developability error
  // (only the topological conditions could keep it), so the patches merged
  // across the line were never checked and the final solve had to fix them
  // DevCond.MaxErr = std::numeric_limits<ScalarType>::max();
  if (SymmetryCheckDev) {
    // NEW: the conditions are computed again on the whole reassembled mesh
    // (the data of the half mesh are not valid anymore) and the symmetry line
    // (and, after the split, its pieces) is removed only where the merged
    // patches are still developable
    std::cout << "Updating the conditions on the reassembled mesh" << std::endl;
    DevCond.DData.Clear();
    PDeco.UpdateAllUnsolvedPatches();
  } else
    DevCond.MaxErr = std::numeric_limits<ScalarType>::max();
  int NumPath0 = PathSampl.SelectedPaths.size();
  PDeco.RemovePaths();

  // if (PDeco.split_removal)
  PDeco.RemoveSplitted(false);
  // ReupdateDevelopFromScratch();
  // restore the threshold: it remained infinite (the error coloring printed
  // MinVal = 1.8e308) until the next DevCond.Init
  DevCond.MaxErr = OldMaxErr;
  std::cout << "Symmetry line: " << NumPath0 << " -> "
            << PathSampl.SelectedPaths.size() << " paths" << std::endl;
}

void UpdateClusterFacesFromPatchM() {
  ClusterFaces.clear();
  ClusterFaces.resize(PatchM.NumPatches());
  for (size_t i = 0; i < Connectivity.size(); i++) {
    int IndexP = PatchM.PData.OriginalFaceToPatch[i];
    ClusterFaces[IndexP].push_back(i);
  }
}

void ParametrizeSolved() {

  FFConnectedComponenent(SolvedFaces, ClusterFaces);

  SplitVertPos = VertPos;
  SplitConnectivity = Connectivity;
  std::vector<int> OriginalVert;
  std::vector<int> FaceCluster;
  Geo::ClusterOperations<ScalarType>::UpdateFaceClusterFromClusterFaces(
      ClusterFaces, FaceCluster);
  SplitMeshFromPartitions(SplitVertPos, SplitConnectivity, OriginalVert,
                          FaceCluster);
  //RemoveUnfererencedVert(SplitVertPos,SplitConnectivity);

  // a component that cannot be parametrized (degenerate triangles of the
  // refinement, ...) gets a planar projection instead of stopping the program
  Geo::UVMultiPatchParam<ScalarType>::MultiPatchParameters MPParam;
  MPParam.exit_on_failure = false;

  std::cout<<"* Parametrizing Original"<<std::endl;
  // WriteOBJ("./testPara.obj",SplitVertPos,SplitConnectivity);
  // WriteOBJ("./testSolved.obj",SolvedVertPos,SolvedFaces);
  
  Geo::UVMultiPatchParam<ScalarType>::Parametrize(SplitVertPos,SplitConnectivity, UVMesh, MPParam);
  
  std::cout<<"* Parametrizing Solved"<<std::endl;
  Geo::UVMultiPatchParam<ScalarType>::Parametrize(SolvedVertPos, SolvedFaces,
                                                  UVSolvedMesh, MPParam);

  std::cout<<"* Parametrizing Refined Original"<<std::endl;
  Geo::UVMultiPatchParam<ScalarType>::Parametrize(
      DevCond.DData.RefinedTargetPos3D, DevCond.DData.RefinedFaces,
      UVRefinedMesh, MPParam);

  std::cout<<"* Parametrizing Refined Solved"<<std::endl;
  Geo::UVMultiPatchParam<ScalarType>::Parametrize(
      DevCond.DData.RefinedSolvedPos3D, DevCond.DData.RefinedFaces,
      UVSolvedRefinedMesh, MPParam);

  RemoveDegenerateConnectivityTriangles<ScalarType>(
      RemeshedSolvedVertPos, RemeshedSolvedFaces, FaceNormalsRemeshedSolved);

  std::vector<Geo::Point3<ScalarType>> FaceNormalsSwap;
  Geo::ComputeNormals(RemeshedSolvedVertPos, RemeshedSolvedFaces,
                      FaceNormalsSwap, VertNormalsRemeshedSolved);

  Geo::getFFAdjacency(RemeshedSolvedFaces, NextFRemeshSolved,
                      NextERemeshSolved);

  std::cout<<"* Parametrizing Remeshed"<<std::endl;
  Geo::UVMultiPatchParam<ScalarType>::Parametrize(
      RemeshedSolvedVertPos, RemeshedSolvedFaces, UVSolvedRemeshedMesh, MPParam);
  
  std::cout<<"DONE!"<<std::endl;


  TriMeshBoxUV.Init(UVSolvedRemeshedMesh);
  std::cout<<"Done UVBox!"<<std::endl;

  // the rulings were drawn with the UV of the refined solved mesh, a different
  // mesh parametrized and packed on its own (other rotation and position of
  // the patches): they did not match the remeshed UV shown. They are mapped
  // on the remeshed mesh UV: two points just inside the ruling are located on
  // the remeshed mesh (inside, so on the right patch and not on the
  // neighbour one at the seam) and the ruling, a straight line in the
  // developed patch, is extended to its ends
  RulingUVPos.clear();
  RulingUVEdges.clear();
  if ((RemeshedSolvedFaces.size() > 0) &&
      (UVSolvedRemeshedMesh.size() == RemeshedSolvedVertPos.size())) {
    Geo::TriangleSpatialIndex<ScalarType> RemIndex;
    RemIndex.Init(RemeshedSolvedVertPos, RemeshedSolvedFaces);
    Geo::Box3<ScalarType> RemBox;
    RemBox.Init(RemeshedSolvedVertPos);
    const ScalarType Inset = 0.05;
    auto LocateUV = [&](const Geo::Point3<ScalarType> &P,
                        Geo::Point2<ScalarType> &UV) {
      int F = -1;
      Geo::Point3<ScalarType> Bary;
      if (!RemIndex.GridClosestBary(RemeshedSolvedVertPos, RemeshedSolvedFaces,
                                    P, RemBox.Diag(), F, Bary))
        return false;
      const std::vector<int> &Fc = RemeshedSolvedFaces[F];
      UV = UVSolvedRemeshedMesh[Fc[0]] * Bary.X +
           UVSolvedRemeshedMesh[Fc[1]] * Bary.Y +
           UVSolvedRemeshedMesh[Fc[2]] * Bary.Z;
      return true;
    };
    const std::vector<Geo::Point3<ScalarType>> &RefPos =
        DevCond.DData.RefinedSolvedPos3D;
    const std::vector<std::pair<int, int>> &DevE =
        DevCond.DData.SolvedDevelopabilityEdges;
    for (size_t i = 0; i < DevE.size(); i++) {
      if ((DevE[i].first >= (int)RefPos.size()) ||
          (DevE[i].second >= (int)RefPos.size()))
        continue;
      Geo::Point3<ScalarType> P0 = RefPos[DevE[i].first];
      Geo::Point3<ScalarType> P1 = RefPos[DevE[i].second];
      Geo::Point3<ScalarType> Q0 = P0 * (1 - Inset) + P1 * Inset;
      Geo::Point3<ScalarType> Q1 = P0 * Inset + P1 * (1 - Inset);
      Geo::Point2<ScalarType> UV0, UV1;
      if (!LocateUV(Q0, UV0) || !LocateUV(Q1, UV1))
        continue;
      // back to the ends (Q0, Q1 are at Inset and 1 - Inset of the ruling)
      Geo::Point2<ScalarType> D = (UV1 - UV0) * (Inset / (1 - 2 * Inset));
      RulingUVPos.push_back(UV0 - D);
      RulingUVPos.push_back(UV1 + D);
      RulingUVEdges.push_back(std::pair<int, int>((int)RulingUVPos.size() - 2,
                                                  (int)RulingUVPos.size() - 1));
    }
  }

  HasUVMapping = true;
}

void UpdateDevelopableColor() {
  if (!developability_cond)
    return;
  assert(DevCond.DData.SolvedFaceDistances.size() == SolvedFaces.size());
  if (DevCond.DData.SolvedFaceDistances.size() == 0)
    return;

  // std::cout<<"Size Distances:"<<Deond.SolvedFaceDistances.size()<<std::endl;

  //    std::vector<ScalarType>::iterator maxElement =
  //    std::max_element(DevCond.DData.SolvedFaceDistances.begin(),
  //                                                                    DevCond.DData.SolvedFaceDistances.end());
  // ScalarType Maxv=(*maxElement);
  // std::cout<<"MAX V:"<<Maxv<<std::endl;
  Geo::GetColorByScalar<ScalarType>(DevCond.DData.SolvedFaceDistances,
                                    DevCond.MaxErr, 0, SolvedFacesColor);
}

// void UpdateFaceColorByDistance(const ScalarType MaxBBErr = 0.1) {
//   ScalarType MaxDist = MeshBox.Diag() * MaxBBErr;
//   Geo::TriangleSpatialIndex<ScalarType> TrIndex;
//   TrIndex.Init(RemeshedSolvedVertPos, RemeshedSolvedFaces);

//   std::vector<ScalarType> DistV(VertPos.size(), MaxDist);
//   for (size_t i = 0; i < OriginalVertPos.size(); i++) {

//     Geo::Point3<ScalarType> TestP = OriginalVertPos[i];
//     int ClosestF;
//     Geo::Point3<ScalarType> ClosestPt;
//     bool found = TrIndex.GridClosest(RemeshedSolvedVertPos,
//     RemeshedSolvedFaces,
//                                      TestP, MaxDist, ClosestF, ClosestPt);
//     if (found)
//       DistV[i] = (ClosestPt - TestP).Norm();

//     DistV[i] = std::min(DistV[i], MaxDist);
//   }

//   std::vector<ScalarType> DistF(Connectivity.size(), 0);
//   for (size_t i = 0; i < Connectivity.size(); i++)
//     for (size_t j = 0; j < 3; j++) {
//       ScalarType VertD = DistV[Connectivity[i][j]];
//       DistF[i] += VertD;
//     }
//   for (size_t i = 0; i < DistF.size(); i++)
//     DistF[i] /= 3;

//   Geo::GetColorByScalar<ScalarType>(DistF, MaxDist, 0, FaceCol);
// }

void UpdateColor() {
  bool has_uv = false;
  std::vector<ScalarType> FaceVal;
  RefinedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      DevCond.DData.RefinedFaces.size(), mesh_color);
  FaceCol =
      std::vector<Geo::Point3<ScalarType>>(Connectivity.size(), mesh_color);
  RemeshedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      RemeshedSolvedFaces.size(), mesh_color);

  switch (CurrCol) {
  case 0:
    FaceCol =
        std::vector<Geo::Point3<ScalarType>>(Connectivity.size(), mesh_color);
    break;
  case 1:
    // PatchM.GetColorFaceByPatch(FaceCol);
    ElemColorByCluster(ClusterFaces, FaceCol);
    break;
  case 2:
    PatchM.GetColorFaceIfDiskLike(FaceCol);
    break;
  case 3:
    PatchM.GetColorByValence(FaceCol);
    break;
  case 4:
    PatchM.GetColorByMatchSingularity(FaceCol);
    break;
  case 5:
    PDeco.GetColorBySolvedPatches(FaceCol);
    break;
  case 6: {
    // UpdateFaceColorByDistance();
    ScalarType MaxVal = MeshBox.Diag() * HausdorffScale;
    ElemColorByHausdorff(VertPos, Connectivity,
                        RemeshedSolvedVertPos,
                         RemeshedSolvedFaces,
                          MaxVal, FaceCol);

    ElemColorByHausdorff(DevCond.DData.RefinedSolvedPos3D,
                         DevCond.DData.RefinedFaces,VertPos, Connectivity, 
                         MaxVal, RefinedFacesColor);
  } break;
  case 7:
    if (HasUVMapping) {
      DevelopableStatistics<ScalarType>::GetFaceColorByDevelopability(
          SplitVertPos, UVMesh, SplitConnectivity, FaceCol,DevelMaxV);

      DevelopableStatistics<ScalarType>::GetFaceColorByDevelopability(
          DevCond.DData.RefinedSolvedPos3D, UVSolvedRefinedMesh,
          DevCond.DData.RefinedFaces, RefinedFacesColor,DevelMaxV);

      DevelopableStatistics<ScalarType>::GetFaceColorByDevelopability(
          RemeshedSolvedVertPos, UVSolvedRemeshedMesh, RemeshedSolvedFaces,
          RemeshedFacesColor,DevelMaxV);
    }
    break;
  default:
    FaceCol =
        std::vector<Geo::Point3<ScalarType>>(Connectivity.size(), mesh_color);
    // code block
  }
  // the ruled surface has its own coloring (Color in its view)
  OldRuledCol = -1;
}


void UpdateRuledColor() {
  RemeshedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      RemeshedSolvedFaces.size(), ruled_mesh_color);
  if (RemeshedSolvedFaces.size() == 0)
    return;
  if (RuledCol == 1) {
    std::vector<std::vector<int>> RuledPatches;
    FFConnectedComponenent(RemeshedSolvedFaces, RuledPatches);
    ElemColorByCluster(RuledPatches, RemeshedFacesColor);
  }
  if (RuledCol == 2) {
    ScalarType MaxVal = MeshBox.Diag() * HausdorffScale;
    ElemColorByHausdorff(RemeshedSolvedVertPos, RemeshedSolvedFaces, VertPos,
                         Connectivity, MaxVal, RemeshedFacesColor);
  }
  OldRuledCol = RuledCol;
}

void UpdateColorsAfterPathChange() {
  PathColors.resize(PathSampl.SelectedPaths.size());
  Geo::ScatterColor<ScalarType>(PathColors);

  Geo::getFFAdjacency(SolvedFaces, NextFSolved, NextESolved);
  Geo::ComputeNormals(SolvedVertPos, SolvedFaces, FaceNormalsSolved,
                      VertNormalsSolved);
  UpdateDevelopableColor();

  UpdateColor();
}

void InitGraph() {
  Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCrossVert, maxQCrossVert);
  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);
  PatchM.SetSingularities(SingIndex, SingValue);
  // PathSampl.avoidSingularities=false;
  Geo::TragingGraphFunctions<ScalarType>::InitFromVertCrossField(
      TGraph, VertPos, Connectivity, VertCurv, drift_penalty, maxAngle,
      diffuse_step);
  TGraph.DeSelectAll(0);
  TGraph.SelectNoteType(Geo::ExitDomain, 0);
  TGraph.SelectNoteType(Geo::TangentDomain, 0);
}

std::vector<std::vector<int>> SplittedSeqV;

void SplitMeshPlane() {
  // RefineMesh<ScalarType>::SplitMeshWithPlane(VertPos, Connectivity,
  //                                            SymmetryPlane);
  // RemoveFacesOnNegativeSide<ScalarType>(VertPos, Connectivity, SymmetryPlane);
  // same cut as the quadrangulator / FlowLoops (MeshSymmetry): the vertices
  // close to the plane are first snapped on it (no slivers along the cut),
  // then split and the negative side removed (no features / corners here)
  {
    std::vector<std::pair<int, int>> NoFeatures;
    std::vector<int> NoCorners;
    ScalarType Tolerance = AvgEdgeLen(VertPos, Connectivity) * 0.1;
    Geo::MeshSymmetry<ScalarType>::CutMeshWithSymmetryPlane(
        VertPos, Connectivity, NoFeatures, NoCorners, SymmetryPlane, Tolerance);
  }
  // MirrorMesh<ScalarType>(VertPos,Connectivity,SymmetryPlane);
  // WriteOBJ("test_mirr.obj",VertPos,Connectivity);

  Geo::getFFAdjacency(Connectivity, NextF, NextE);

  // get the splitted edges
  std::vector<std::vector<int>> BorderVSeq;
  getBorderSequncesVert(Connectivity, NextF, NextE, BorderVSeq);

  // SplittedSeqE.resize(BorderVSeq.size());

  // then check if on the border or not
  //ScalarType EPS = 0.00000001;
  ScalarType EPS = 0.000001;

  std::set<int> newCorners;
  std::cout << "* There are:" << BorderVSeq.size() << "  border sequences"
            << std::endl;

  for (size_t i = 0; i < BorderVSeq.size(); i++) {
    for (size_t j = 0; j < BorderVSeq[i].size(); j++) {
      int IndV0 = BorderVSeq[i][j];
      int IndV1 = BorderVSeq[i][(j + 1) % BorderVSeq[i].size()];
      Geo::Point3<ScalarType> Pos0 = VertPos[IndV0];
      Geo::Point3<ScalarType> Pos1 = VertPos[IndV1];
      ScalarType DistV0 = SymmetryPlane.SignedDistance(Pos0);
      ScalarType DistV1 = SymmetryPlane.SignedDistance(Pos1);
      bool OnPL0 = fabs(DistV0) < EPS;
      bool OnPL1 = fabs(DistV1) < EPS;

      if (OnPL0 && (!OnPL1))
        newCorners.insert(IndV0);
      if ((!OnPL0) && OnPL1)
        newCorners.insert(IndV1);
    }
  }
  std::cout << "* Symm There are:" << newCorners.size() << "  corners"
            << std::endl;

  std::vector<std::vector<int>> FilteredSeq;
  for (size_t i = 0; i < BorderVSeq.size(); i++) {
    int StartPos = 0;
    // check if there is a starting vert
    for (size_t j = 0; j < BorderVSeq[i].size(); j++) {
      int IndV0 = BorderVSeq[i][j];
      // if (newCorners.count(IndV0) > 0)
      //   StartPos = j;
      // break;
      // (the break was outside the if: StartPos was always 0, and a sequence
      // starting inside a run on the plane split that run in two)
      if (newCorners.count(IndV0) > 0) {
        StartPos = j;
        break;
      }
    }

    // check if there is a starting vert
    FilteredSeq.resize(FilteredSeq.size() + 1);
    int sizeSeq = BorderVSeq[i].size();
    for (int j = 0; j < sizeSeq; j++) {
      int IndexS0 = (j + StartPos) % sizeSeq;
      int IndexS1 = (j + 1 + StartPos) % sizeSeq;
      int IndV0 = BorderVSeq[i][IndexS0];
      int IndV1 = BorderVSeq[i][IndexS1];
      Geo::Point3<ScalarType> Pos0 = VertPos[IndV0];
      Geo::Point3<ScalarType> Pos1 = VertPos[IndV1];

      ScalarType DistV0 = SymmetryPlane.SignedDistance(Pos0);
      ScalarType DistV1 = SymmetryPlane.SignedDistance(Pos1);
      bool OnPL0 = fabs(DistV0) < EPS;
      bool OnPL1 = fabs(DistV1) < EPS;

      if (OnPL0 && OnPL1) {
        FilteredSeq.back().push_back(IndV0);
        FilteredSeq.back().push_back(IndV1);
      } else {
        FilteredSeq.resize(FilteredSeq.size() + 1);
      }
    }
  }

  SplittedSeqV.clear();
  std::cout << "* There are:" << FilteredSeq.size() << "  filtered sequences"
            << std::endl;

  for (size_t i = 0; i < FilteredSeq.size(); i++) {
    // Use std::unique to rearrange elements and get an iterator pointing to the
    // new end
    auto newEnd = std::unique(FilteredSeq[i].begin(), FilteredSeq[i].end());
    // Erase elements from the new end to the original end
    FilteredSeq[i].erase(newEnd, FilteredSeq[i].end());
    if (FilteredSeq[i].size() > 0)
      SplittedSeqV.push_back(FilteredSeq[i]);
  }
  std::cout << "* There are:" << SplittedSeqV.size() << " on symmetry sequences"
            << std::endl;

  ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);
  Geo::getFFAdjacency(Connectivity, NextF, NextE);

  SolvedVertPos = VertPos;
  SolvedFaces = Connectivity;
  NextFSolved = NextF;
  NextESolved = NextE;
  FaceNormalsSolved = FaceNormals;
  VertNormalsSolved = VertNormals;
  SolvedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
  RefinedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
  UpdateColor();
}

// void ReassembleMesh() {
//   std::set<int> MiddleV;
//   for (size_t i = 0; i < SplittedSeqV.size(); i++)
//     MiddleV.insert(SplittedSeqV[i].begin(), SplittedSeqV[i].end());

//   // save position and direction
//   std::vector<std::vector<Geo::Point3<ScalarType>>> SeqNodePos;
//   std::vector<std::vector<Geo::Point3<ScalarType>>> SeqNodeDir;

//   // add current ones
//   for (size_t i = 0; i < PathSampl.SelectedPaths.size(); i++) {
//     SeqNodePos.resize(SeqNodePos.size() + 1);
//     SeqNodeDir.resize(SeqNodeDir.size() + 1);

//     for (size_t j = 0; j < PathSampl.SelectedPaths[i].size(); j++) {
//       int IndexN = PathSampl.SelectedPaths[i][j];
//       int IndexV = Field::CrossFieldGraph::ElemOfNode(IndexN);
//       Geo::Point3<ScalarType> Pos = VertPos[IndexV];
//       SeqNodePos.back().push_back(Pos);
//       int IndexDir = Field::CrossFieldGraph::DirOfNode(IndexN);
//       Geo::Point3<ScalarType> Dir = VertCurv[IndexV].GetDirection(IndexDir);
//       SeqNodeDir.back().push_back(Dir);
//     }

//     // and mirrored
//     SeqNodePos.resize(SeqNodePos.size() + 1);
//     SeqNodeDir.resize(SeqNodeDir.size() + 1);

//     for (size_t j = 0; j < PathSampl.SelectedPaths[i].size(); j++) {
//       int IndexN = PathSampl.SelectedPaths[i][j];
//       int IndexV = Field::CrossFieldGraph::ElemOfNode(IndexN);
//       Geo::Point3<ScalarType> Pos = VertPos[IndexV];
//       SeqNodePos.back().push_back(SymmetryPlane.Mirror(Pos));
//       int IndexDir = Field::CrossFieldGraph::DirOfNode(IndexN);
//       Geo::Point3<ScalarType> Dir = VertCurv[IndexV].GetDirection(IndexDir);

//       Geo::Plane3<ScalarType> MirrDirPlane = SymmetryPlane;
//       MirrDirPlane.Offset() = 0;
//       SeqNodeDir.back().push_back(MirrDirPlane.Mirror(-Dir));
//       // SeqNodeDir.back().push_back(MirrDirPlane.Mirror(Dir));
//     }
//     std::reverse(SeqNodePos.begin(), SeqNodePos.end());
//     std::reverse(SeqNodeDir.begin(), SeqNodeDir.end());
//   }

//   // mirror the mesh
//   MirrorMesh<ScalarType>(VertPos, Connectivity, SymmetryPlane, MiddleV);

//   std::vector<Field::CrossF<ScalarType>> FaceCurvMirr, VertCurvMirr;
//   FaceCurvMirr = FaceCurv;
//   VertCurvMirr = VertCurv;

//   MirrorCross(VertCurvMirr, SymmetryPlane);
//   MirrorCross(FaceCurvMirr, SymmetryPlane);

//   // then mirror the field
//   VertCurv.insert(VertCurv.end(), VertCurvMirr.begin(), VertCurvMirr.end());
//   FaceCurv.insert(FaceCurv.end(), FaceCurvMirr.begin(), FaceCurvMirr.end());

//   UpdateCrossPositionFromMesh(VertPos, Connectivity, VertCurv, FaceCurv);

//   ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);

//   MakeDirectionNormalCoherent(VertNormals, VertCurv);
//   MakeDirectionNormalCoherent(FaceNormals, FaceCurv);

//   Geo::getFFAdjacency(Connectivity, NextF, NextE);
//   GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
//                        SingValue);
//   UpdateColor();

//   // create search structure for vert
//   std::vector<Geo::Point3<ScalarType>> MirroredPos = VertPos;
//   std::vector<std::vector<int>> MirroredConnectivity = Connectivity;
//   std::vector<Field::CrossF<ScalarType>> MirroredVertCurv = VertCurv;
//   std::vector<Field::CrossF<ScalarType>> MirroredFaceCurv = FaceCurv;

//   Geo::PointSpatialIndex<ScalarType> PIndex;
//   PIndex.Init(MirroredPos);
//   Geo::TriangleSpatialIndex<ScalarType> TriIndex;
//   TriIndex.Init(MirroredPos, MirroredConnectivity);

//   // save splitted pos
//   std::vector<std::vector<Geo::Point3<ScalarType>>> SplittedSeqPos;
//   SplittedSeqPos.resize(SplittedSeqV.size());
//   for (size_t i = 0; i < SplittedSeqV.size(); i++)
//     for (size_t j = 0; j < SplittedSeqV[i].size(); j++) {
//       int IndexV = SplittedSeqV[i][j];
//       Geo::Point3<ScalarType> Pos = VertPos[IndexV];
//       SplittedSeqPos[i].push_back(Pos);
//     }

//   // THEN REMOVE DUPLICATED VERTX
//   RemoveDuplicatedVert(VertPos, Connectivity);
//   Geo::getFFAdjacency(Connectivity, NextF, NextE);
  
//   std::map<Geo::Point3<ScalarType>, int> PosIdx;
//   for (size_t i = 0; i < VertPos.size(); i++)
//     PosIdx[VertPos[i]] = i;

//   // retrieve splitted pos
//   SplittedSeqV.clear();
//   SplittedSeqV.resize(SplittedSeqPos.size());
//   for (size_t i = 0; i < SplittedSeqPos.size(); i++)
//     for (size_t j = 0; j < SplittedSeqPos[i].size(); j++) {
//       Geo::Point3<ScalarType> Pos = SplittedSeqPos[i][j];
//       assert(PosIdx.count(Pos) > 0);
//       int IndexV = PosIdx[Pos];
//       SplittedSeqV[i].push_back(IndexV);
//     }

//   // reassign field
//   VertCurv.clear();
//   FaceCurv.clear();
//   for (size_t i = 0; i < VertPos.size(); i++) {
//     int closestIdx = -1;
//     bool found = PIndex.GridClosest(MirroredPos, VertPos[i],
//                                     MeshBox.Diag() * 0.01, closestIdx);

//     assert(found);
//     assert(closestIdx >= 0);
//     assert(closestIdx < (int)MirroredPos.size());
//     assert(closestIdx < (int)MirroredVertCurv.size());
//     VertCurv.push_back(MirroredVertCurv[closestIdx]);
//   }

//   for (size_t i = 0; i < Connectivity.size(); i++) {
//     Geo::Point3<ScalarType> Bary(0, 0, 0);
//     Bary += VertPos[Connectivity[i][0]];
//     Bary += VertPos[Connectivity[i][1]];
//     Bary += VertPos[Connectivity[i][2]];
//     Bary /= 3;

//     int closestIdx = -1;
//     Geo::Point3<ScalarType> closest_p;
//     bool found = TriIndex.GridClosest(MirroredPos, MirroredConnectivity, Bary,
//                                       MeshBox.Diag(), closestIdx, closest_p);

//     assert(found);
//     assert(closestIdx >= 0);
//     assert(closestIdx < (int)MirroredConnectivity.size());
//     assert(closestIdx < (int)MirroredFaceCurv.size());
//     FaceCurv.push_back(MirroredFaceCurv[closestIdx]);
//   }
//   UpdateCrossPositionFromMesh(VertPos, Connectivity, VertCurv, FaceCurv);
//   ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);
 
//   MakeDirectionNormalCoherent(VertNormals, VertCurv);
//   MakeDirectionNormalCoherent(FaceNormals, FaceCurv);

//   // reassign paths
//   InitGraph();

//   //    std::vector<std::vector<Geo::Point3<ScalarType> > > SeqNodePos;
//   //    std::vector<std::vector<int> > SeqNodeDir;

//   std::vector<std::vector<int>> NewSelectedPaths;
//   for (size_t i = 0; i < SeqNodePos.size(); i++) {
//     NewSelectedPaths.resize(NewSelectedPaths.size() + 1);
//     for (size_t j = 0; j < SeqNodePos[i].size(); j++) {
//       Geo::Point3<ScalarType> Pos = SeqNodePos[i][j];
//       ScalarType minD = std::numeric_limits<ScalarType>::max();
//       int VertIdx = -1;
//       for (size_t v = 0; v < VertPos.size(); v++) {
//         if ((VertPos[v] - Pos).Norm() > minD)
//           continue;
//         minD = (VertPos[v] - Pos).Norm();
//         VertIdx = v;
//       }
//       assert(VertIdx != -1);
//       Geo::Point3<ScalarType> TargetD = SeqNodeDir[i][j];

//       //            int BestD=-1;
//       //            ScalarType bestDot=-1;
//       //            for (size_t d=0;d<4;d++)
//       //            {
//       //                Geo::Point3<ScalarType>
//       //                TestD=VertCurv[VertIdx].GetDirection(d); ScalarType
//       //                testDot=Geo::Dot(TargetD,TestD); if
//       //                (testDot<bestDot)continue; BestD=d; bestDot=testDot;
//       //            }
//       int DirIdx = VertCurv[VertIdx].BestDirectionI(TargetD);
//       int NodeIdx = Field::CrossFieldGraph::NodeOfElemDir(VertIdx, DirIdx);
//       NewSelectedPaths.back().push_back(NodeIdx);
//     }

//   }

//   std::cout << "There are " << SplittedSeqV.size() << " split seq" << std::endl;
//   for (size_t i = 0; i < SplittedSeqV.size(); i++) {
//     std::vector<int> MidSeq;
//     bool found = Geo::PathFunctions<ScalarType>::ReconstructPathFromElem(
//         TGraph, SplittedSeqV[i], MidSeq);
//     if (!found)
//       std::cout << "ERROR not found middle sequence" << std::endl;
//     assert(found);
//     if (found)
//       NewSelectedPaths.push_back(MidSeq);
//   }

//   PathSampl.SelectedPaths = NewSelectedPaths;
//   // PathSampl.MergeCollinearPath();

//   UpdateColorsAfterPathChange();

//   SolvedVertPos = VertPos;
//   SolvedFaces = Connectivity;
//   NextFSolved = NextF;
//   NextESolved = NextE;
//   FaceNormalsSolved = FaceNormals;
//   VertNormalsSolved = VertNormals;
//   SolvedFacesColor = std::vector<Geo::Point3<ScalarType>>(
//       SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
//   RefinedFacesColor = std::vector<Geo::Point3<ScalarType>>(
//       SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));

//   UpdateColor();

//   PatchM.Reset();
//   PatchM.Init();
//   std::vector<int> UpdPatches;
//   PatchM.Update(UpdPatches);
// }


void ReassembleMesh() {
  std::set<int> MiddleV;
  for (size_t i = 0; i < SplittedSeqV.size(); i++)
    MiddleV.insert(SplittedSeqV[i].begin(), SplittedSeqV[i].end());

  // save position and direction
  std::vector<std::vector<Geo::Point3<ScalarType>>> SeqNodePos;
  std::vector<std::vector<Geo::Point3<ScalarType>>> SeqNodeDir;

  // add current ones
  for (size_t i = 0; i < PathSampl.SelectedPaths.size(); i++) {
    SeqNodePos.resize(SeqNodePos.size() + 1);
    SeqNodeDir.resize(SeqNodeDir.size() + 1);

    for (size_t j = 0; j < PathSampl.SelectedPaths[i].size(); j++) {
      int IndexN = PathSampl.SelectedPaths[i][j];
      int IndexV = Field::CrossFieldGraph::ElemOfNode(IndexN);
      Geo::Point3<ScalarType> Pos = VertPos[IndexV];
      SeqNodePos.back().push_back(Pos);
      int IndexDir = Field::CrossFieldGraph::DirOfNode(IndexN);
      Geo::Point3<ScalarType> Dir = VertCurv[IndexV].GetDirection(IndexDir);
      SeqNodeDir.back().push_back(Dir);
    }

    // and mirrored
    SeqNodePos.resize(SeqNodePos.size() + 1);
    SeqNodeDir.resize(SeqNodeDir.size() + 1);

    for (size_t j = 0; j < PathSampl.SelectedPaths[i].size(); j++) {
      int IndexN = PathSampl.SelectedPaths[i][j];
      int IndexV = Field::CrossFieldGraph::ElemOfNode(IndexN);
      Geo::Point3<ScalarType> Pos = VertPos[IndexV];
      SeqNodePos.back().push_back(SymmetryPlane.Mirror(Pos));
      int IndexDir = Field::CrossFieldGraph::DirOfNode(IndexN);
      Geo::Point3<ScalarType> Dir = VertCurv[IndexV].GetDirection(IndexDir);

      Geo::Plane3<ScalarType> MirrDirPlane = SymmetryPlane;
      MirrDirPlane.Offset() = 0;
      SeqNodeDir.back().push_back(MirrDirPlane.Mirror(Dir));
      // SeqNodeDir.back().push_back(MirrDirPlane.Mirror(Dir));
    }
    std::reverse(SeqNodePos.begin(), SeqNodePos.end());
    std::reverse(SeqNodeDir.begin(), SeqNodeDir.end());
  }

  // mirror the mesh
  MirrorMesh<ScalarType>(VertPos, Connectivity, SymmetryPlane, MiddleV);
  
  std::vector<Field::CrossF<ScalarType>> FaceCurvMirr, VertCurvMirr;
  FaceCurvMirr = FaceCurv;
  VertCurvMirr = VertCurv;

  MirrorCross(VertCurvMirr, SymmetryPlane);
  MirrorCross(FaceCurvMirr, SymmetryPlane);

  // then mirror the field
  VertCurv.insert(VertCurv.end(), VertCurvMirr.begin(), VertCurvMirr.end());
  FaceCurv.insert(FaceCurv.end(), FaceCurvMirr.begin(), FaceCurvMirr.end());

  UpdateCrossPositionFromMesh(VertPos, Connectivity, VertCurv, FaceCurv);

  ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);

  MakeDirectionNormalCoherent(VertNormals, VertCurv);
  MakeDirectionNormalCoherent(FaceNormals, FaceCurv);

  Geo::getFFAdjacency(Connectivity, NextF, NextE);
  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);
  UpdateColor();

  // create search structure for vert
  std::vector<Geo::Point3<ScalarType>> MirroredPos = VertPos;
  std::vector<std::vector<int>> MirroredConnectivity = Connectivity;
  std::vector<Field::CrossF<ScalarType>> MirroredVertCurv = VertCurv;
  std::vector<Field::CrossF<ScalarType>> MirroredFaceCurv = FaceCurv;

  Geo::PointSpatialIndex<ScalarType> PIndex;
  PIndex.Init(MirroredPos);
  Geo::TriangleSpatialIndex<ScalarType> TriIndex;
  TriIndex.Init(MirroredPos, MirroredConnectivity);

  // save splitted pos
  std::vector<std::vector<Geo::Point3<ScalarType>>> SplittedSeqPos;
  SplittedSeqPos.resize(SplittedSeqV.size());
  for (size_t i = 0; i < SplittedSeqV.size(); i++)
    for (size_t j = 0; j < SplittedSeqV[i].size(); j++) {
      int IndexV = SplittedSeqV[i][j];
      Geo::Point3<ScalarType> Pos = VertPos[IndexV];
      SplittedSeqPos[i].push_back(Pos);
    }

  // THEN REMOVE DUPLICATED VERTX
  RemoveDuplicatedVert(VertPos, Connectivity);
  // WriteOBJ("testMirr.obj",VertPos, Connectivity);
  // exit(0);

  Geo::getFFAdjacency(Connectivity, NextF, NextE);
  
  std::map<Geo::Point3<ScalarType>, int> PosIdx;
  for (size_t i = 0; i < VertPos.size(); i++)
    PosIdx[VertPos[i]] = i;

  // retrieve splitted pos
  SplittedSeqV.clear();
  SplittedSeqV.resize(SplittedSeqPos.size());
  for (size_t i = 0; i < SplittedSeqPos.size(); i++)
    for (size_t j = 0; j < SplittedSeqPos[i].size(); j++) {
      Geo::Point3<ScalarType> Pos = SplittedSeqPos[i][j];
      assert(PosIdx.count(Pos) > 0);
      int IndexV = PosIdx[Pos];
      SplittedSeqV[i].push_back(IndexV);
    }

  // reassign field
  VertCurv.clear();
  FaceCurv.clear();
  for (size_t i = 0; i < VertPos.size(); i++) {
    int closestIdx = -1;
    bool found = PIndex.GridClosest(MirroredPos, VertPos[i],
                                    MeshBox.Diag() * 0.01, closestIdx);

    assert(found);
    assert(closestIdx >= 0);
    assert(closestIdx < (int)MirroredPos.size());
    assert(closestIdx < (int)MirroredVertCurv.size());
    VertCurv.push_back(MirroredVertCurv[closestIdx]);
  }

  for (size_t i = 0; i < Connectivity.size(); i++) {
    Geo::Point3<ScalarType> Bary(0, 0, 0);
    Bary += VertPos[Connectivity[i][0]];
    Bary += VertPos[Connectivity[i][1]];
    Bary += VertPos[Connectivity[i][2]];
    Bary /= 3;

    int closestIdx = -1;
    Geo::Point3<ScalarType> closest_p;
    bool found = TriIndex.GridClosest(MirroredPos, MirroredConnectivity, Bary,
                                      MeshBox.Diag(), closestIdx, closest_p);

    assert(found);
    assert(closestIdx >= 0);
    assert(closestIdx < (int)MirroredConnectivity.size());
    assert(closestIdx < (int)MirroredFaceCurv.size());
    FaceCurv.push_back(MirroredFaceCurv[closestIdx]);
  }
  UpdateCrossPositionFromMesh(VertPos, Connectivity, VertCurv, FaceCurv);
  ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);
 
  MakeDirectionNormalCoherent(VertNormals, VertCurv);
  MakeDirectionNormalCoherent(FaceNormals, FaceCurv);

  // reassign paths
  InitGraph();

  //    std::vector<std::vector<Geo::Point3<ScalarType> > > SeqNodePos;
  //    std::vector<std::vector<int> > SeqNodeDir;

  std::vector<std::vector<int>> NewSelectedPaths;
  for (size_t i = 0; i < SeqNodePos.size(); i++) {
    NewSelectedPaths.resize(NewSelectedPaths.size() + 1);
    for (size_t j = 0; j < SeqNodePos[i].size(); j++) {
      Geo::Point3<ScalarType> Pos = SeqNodePos[i][j];
      ScalarType minD = std::numeric_limits<ScalarType>::max();
      int VertIdx = -1;
      for (size_t v = 0; v < VertPos.size(); v++) {
        if ((VertPos[v] - Pos).Norm() > minD)
          continue;
        minD = (VertPos[v] - Pos).Norm();
        VertIdx = v;
      }
      assert(VertIdx != -1);
      Geo::Point3<ScalarType> TargetD = SeqNodeDir[i][j];

      //            int BestD=-1;
      //            ScalarType bestDot=-1;
      //            for (size_t d=0;d<4;d++)
      //            {
      //                Geo::Point3<ScalarType>
      //                TestD=VertCurv[VertIdx].GetDirection(d); ScalarType
      //                testDot=Geo::Dot(TargetD,TestD); if
      //                (testDot<bestDot)continue; BestD=d; bestDot=testDot;
      //            }
      int DirIdx = VertCurv[VertIdx].BestDirectionI(TargetD);
      int NodeIdx = Field::CrossFieldGraph::NodeOfElemDir(VertIdx, DirIdx);
      NewSelectedPaths.back().push_back(NodeIdx);
    }

  }

  std::cout << "There are " << SplittedSeqV.size() << " split seq" << std::endl;
  for (size_t i = 0; i < SplittedSeqV.size(); i++) {
    std::vector<int> MidSeq;
    bool found = Geo::PathFunctions<ScalarType>::ReconstructPathFromElem(
        TGraph, SplittedSeqV[i], MidSeq);
    if (!found)
      std::cout << "ERROR not found middle sequence" << std::endl;
    assert(found);
    if (found)
      NewSelectedPaths.push_back(MidSeq);
  }

  PathSampl.SelectedPaths = NewSelectedPaths;
  // PathSampl.MergeCollinearPath();

  UpdateColorsAfterPathChange();

  SolvedVertPos = VertPos;
  SolvedFaces = Connectivity;
  NextFSolved = NextF;
  NextESolved = NextE;
  FaceNormalsSolved = FaceNormals;
  VertNormalsSolved = VertNormals;
  SolvedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
  RefinedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));

  UpdateColor();

  PatchM.Reset();
  PatchM.Init();
  std::vector<int> UpdPatches;
  // PatchM.Update(UpdPatches);
  // new library: Update takes explicit added/removed paths,
  // UpdateAuto finds them (same behaviour as the old Update)
  PatchM.UpdateAuto(UpdPatches);
}

bool UpdateConditions() {
  bool has_changed = false;
  //    has_changed|=old_single_boundary_cond!=single_boundary_cond;
  //    has_changed|=old_disk_like_cond!=disk_like_cond;
  has_changed |= old_single_sing_cond != single_sing_cond;
  has_changed |= old_match_sing_cond != match_sing_cond;
  has_changed |= old_developability_cond != developability_cond;
  // has_changed|=old_MinSides!=MinSides;
  has_changed |= old_MaxSides != MaxSides;
  has_changed |= OldMaxDevErr != MaxDevErr;
  has_changed |= old_gauss_cond != gauss_cond;
  has_changed |= old_MaxGaussCurv != MaxGaussCurv;

  //    old_single_boundary_cond=single_boundary_cond;
  //    old_disk_like_cond=disk_like_cond;
  old_single_sing_cond = single_sing_cond;
  old_match_sing_cond = match_sing_cond;
  // old_MinSides=MinSides;
  old_MaxSides = MaxSides;
  old_developability_cond = developability_cond;
  OldMaxDevErr = MaxDevErr;
  old_gauss_cond = gauss_cond;
  old_MaxGaussCurv = MaxGaussCurv;

  return has_changed;
}

void InitConditions() {
  std::cout << "INIT CONDITIONS" << std::endl;
  PDeco.ClearConditions();

  //    if (single_boundary_cond)
  //        PDeco.AddCondition(&SingCond);
  //    if (disk_like_cond)
  //        PDeco.AddCondition(&DiskCond);

  if (single_sing_cond)
    PDeco.AddCondition(&SingleSingCond);
  if (match_sing_cond)
    PDeco.AddCondition(&MatchSingCond);
  if (arap_cond) {
    PDeco.AddCondition(&ArapCond);
  }
  // if ((MinSides>0)||(MaxSides>0))
  if (MaxSides > 0) {
    SideCond.minCornerNum = 0;
    SideCond.maxCornerNum = MaxSides;
    PDeco.AddCondition(&SideCond);
  }

  if (developability_cond) {
    // DiskLike is checked also in DevCond::IsCorrect, but DevCond is not
    // mandatory: without this the final removal can merge patches into
    // annuli, that are then deleted by RemoveNotTopologicallyOK
    PDeco.AddCondition(&DiskCond);
    // cheap, added before the developability (EarlyRejectConditions removed)
    // with EarlyRejectConditions the
    // patches with too much curvature are rejected before ARAP + refinement
    if (gauss_cond) {
      GaussCond.MaxTotalCurvature = MaxGaussCurv;
      PDeco.AddCondition(&GaussCond);
    }
    DevCond.ArapConvergenceThr = ArapConvergenceThr;
    DevCond.Init(MeshBox.Diag() * MaxDevErr,
                 MeshBox.Diag() * opt_ruling_constant);
    PDeco.AddCondition(&DevCond);
  }
}

void InitTracing() {
  // PathN.clear();
  PathSampl.Init();
  PathSampl.SampleCandidates(true);
}

void UpdateDevelopableResult() {

  Geo::getFFAdjacency(SolvedFaces, NextFSolved, NextESolved);
  Geo::ComputeNormals(SolvedVertPos, SolvedFaces, FaceNormalsSolved,
                      VertNormalsSolved);

  Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
                      NextERefinedSolved);
  Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
                      DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
                      VertNormalsRefinedSolved);

  Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
                      DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
                      VertNormalsRefinedTarget);

  UpdateDevelopableColor();
}

// void ReupdateDevelopFromScratch(bool reUpdpatch = true) {
// returns true if the developable result has been updated
bool ReupdateDevelopFromScratch(bool reUpdpatch = true) {
  if (RulingModeFinal == 0)
    DevCond.SType = STStochastic;
  else
    DevCond.SType = STBBorderDist;

  // DevCond.writeDebug=false;

  // values restored at the end: forcing them to false changed the
  // decomposition of the next run (the constructor sets
  // make_border_consistent=true), two consecutive runs gave different results
  bool OldFinalSmooth = DevCond.final_smooth;
  bool OldMakeBorderConsistent = DevCond.make_border_consistent;

  DevCond.final_smooth = true;

  DevCond.make_border_consistent = true;//(!Symmetrize);
  // std::cout<<"MAKE BORDER CONS:"<<DevCond.make_border_consistent<<std::endl;
  DevCond.Init(MeshBox.Diag() * MaxDevErr,
               MeshBox.Diag() * opt_ruling_constant * final_ruling_constant);
  std::cout << "updated ruling lines" << std::endl;
  if (reUpdpatch)
    DevCond.UpdateAllPatches(PatchM);
  std::cout << "solving system" << std::endl;
  // DevCond.writeDebug=true;
  // DevCond.make_border_consistent=false;
  bool hasUpd = DevCond.UpdateGlobalData(PatchM);
  //WriteOBJ("dedede.obj",DevCond.DData.RefinedTargetPos3D,DevCond.DData.RefinedFaces);

  // DevCond.make_border_consistent=true;
  if (hasUpd) {
    std::cout << "updated correctly" << std::endl;
    DrawSelectedPaths = false;
    showMesh = false;
    showInitialMeshing = true;
    showRefined = false;
    showDevelopableConstraints = true;
  } else
    std::cout << "NOT updated" << std::endl;

  std::cout << "updating developable results" << std::endl;
  UpdateDevelopableResult();
  std::cout << "DONE" << std::endl;

  // DevCond.final_smooth = false;
  // DevCond.make_border_consistent = false;
  DevCond.final_smooth = OldFinalSmooth;
  DevCond.make_border_consistent = OldMakeBorderConsistent;
  return hasUpd;
}

// DEBUG: the patches that cannot be parametrized after a failed update are
// saved as noparam_step<Step>_patch<P>.obj (positions of the failed update)
// and noparam_step<Step>_patch<P>_ref.obj (RefVertPos, e.g. before the
// smoothing), with a diagnosis line in the log
void DumpNotParametrizedPatches(int Step,
                                const std::vector<Geo::Point3<ScalarType>> &RefVertPos) {
  int NumDumped = 0;
  for (size_t i = 0; i < PatchM.NumPatches(); i++) {
    if (PatchM.isEmpty(i))
      continue;
    if ((i < DevCond.DData.PerPatchHasParam.size()) &&
        DevCond.DData.PerPatchHasParam[i])
      continue;
    const std::vector<Geo::Point3<ScalarType>> &SubPos =
        PatchM.PData.SubPatchVertPos[i];
    const std::vector<std::vector<int>> &SubFaces = PatchM.PData.SubPatchFaces[i];
    const std::vector<int> &ToOrig = PatchM.PData.SubPatchVertToOriginal[i];

    std::vector<Geo::Point3<ScalarType>> RefPos(SubPos.size());
    bool HasRef = (RefVertPos.size() > 0);
    for (size_t j = 0; j < ToOrig.size(); j++)
      RefPos[j] = (HasRef && (ToOrig[j] < (int)RefVertPos.size()))
                      ? RefVertPos[ToOrig[j]]
                      : SubPos[j];

    // degenerate and folded faces (w.r.t. the reference positions)
    Geo::Box3<ScalarType> BB;
    BB.Init(SubPos);
    ScalarType AreaThr = BB.Diag() * BB.Diag() * 1e-10;
    ScalarType MinA = std::numeric_limits<ScalarType>::max(), AvgA = 0;
    int NumDegenerate = 0, NumFolded = 0;
    for (size_t f = 0; f < SubFaces.size(); f++) {
      const Geo::Point3<ScalarType> &P0 = SubPos[SubFaces[f][0]];
      const Geo::Point3<ScalarType> &P1 = SubPos[SubFaces[f][1]];
      const Geo::Point3<ScalarType> &P2 = SubPos[SubFaces[f][2]];
      Geo::Point3<ScalarType> N = Cross(P1 - P0, P2 - P0);
      ScalarType A = N.Norm() / 2;
      MinA = std::min(MinA, A);
      AvgA += A;
      if (A < AreaThr)
        NumDegenerate++;
      const Geo::Point3<ScalarType> &R0 = RefPos[SubFaces[f][0]];
      const Geo::Point3<ScalarType> &R1 = RefPos[SubFaces[f][1]];
      const Geo::Point3<ScalarType> &R2 = RefPos[SubFaces[f][2]];
      Geo::Point3<ScalarType> NR = Cross(R1 - R0, R2 - R0);
      if (Geo::Dot(N, NR) < 0)
        NumFolded++;
    }
    if (SubFaces.size() > 0)
      AvgA /= SubFaces.size();

    std::cout << "NOPARAM step " << Step << " patch " << i << ": V "
              << SubPos.size() << " F " << SubFaces.size() << " disk "
              << PatchM.isDiskLike(i) << " borders " << PatchM.NumBorders(i)
              << " genus " << PatchM.Genus(i) << " degenerate " << NumDegenerate
              << " folded " << NumFolded << " minA " << MinA << " avgA " << AvgA
              << std::endl;

    std::string Name =
        "noparam_step" + std::to_string(Step) + "_patch" + std::to_string(i);
    WriteOBJ(Name + ".obj", SubPos, SubFaces);
    if (HasRef)
      WriteOBJ(Name + "_ref.obj", RefPos, SubFaces);
    NumDumped++;
  }
  std::cout << "NOPARAM: saved " << NumDumped << " patches" << std::endl;
}

bool IteFixAllBorder = false;
bool IteFixAllCorner = false;
bool IteFixBorderCorner = true;

void IterativeReupdateDevelopFromScratch(int iteN = 10,
                                         bool FixAllBorder = false,
                                         bool FixAllCorner = false,
                                         bool FixBorderCorner = true) {
  std::vector<Geo::Point3<ScalarType>> SavedVertPos = VertPos;
  std::vector<Geo::Point3<ScalarType>> PrevSolvedPos;
  for (size_t i = 0; i < iteN; i++) {
    std::cout << "STEP: " << i << std::endl;
    // std::cout<<"Size0:"<<VertPos.size()<<std::endl;
    // std::cout<<"Size1:"<<SolvedVertPos.size()<<std::endl;

    // ReupdateDevelopFromScratch(true);
    // the smoothing of the previous step can make some patch not
    // parametrizable: in that case the update fails and leaves partial data
    // (the remeshing and the parametrization then crash), so keep the result
    // of the last step that succeeded and stop
    DevCond.SaveStatus();
    // patches not parametrizable kept without rulings only at the first step
    DevCond.keep_unparam_patches = (i == 0);
    if (!ReupdateDevelopFromScratch(true)) {
      std::cout << "WARNING: step " << i
                << " not updated, keeping the result of the previous step"
                << std::endl;
      // DEBUG: which patches cannot be parametrized, and why
      DumpNotParametrizedPatches((int)i, SavedVertPos);
      DevCond.RestoreStatus();
      UpdateDevelopableResult();
      break;
    }

    // stop when the solution does not move anymore
    if ((IteConvergenceThr > 0) &&
        (PrevSolvedPos.size() == SolvedVertPos.size())) {
      ScalarType MaxMove = 0;
      for (size_t k = 0; k < SolvedVertPos.size(); k++)
        MaxMove = std::max(MaxMove, (SolvedVertPos[k] - PrevSolvedPos[k]).Norm());
      MaxMove /= MeshBox.Diag();
      std::cout << "Step " << i << " max move " << MaxMove << " of the diagonal"
                << std::endl;
      if (MaxMove < IteConvergenceThr) {
        std::cout << "Converged at step " << i << std::endl;
        break;
      }
    }
    PrevSolvedPos = SolvedVertPos;

    // // get the border
    // std::vector<bool> IsB;
    // Geo::getBorderVert(Connectivity, IsB);

    std::vector<int> FixedV;

    std::vector<size_t> BorderV;
    Geo::getBorderVert(Connectivity, BorderV);
    std::vector<int> CornerV;
    PatchM.GetAllCorners(CornerV);

    if (FixAllBorder)
      for (size_t i = 0; i < BorderV.size(); i++)
        FixedV.push_back(BorderV[i]);

    if (FixAllCorner)
      FixedV.insert(FixedV.end(), CornerV.begin(), CornerV.end());

    if (FixBorderCorner) {
      std::set<int> BordeSet;
      for (size_t i = 0; i < BorderV.size(); i++)
        BordeSet.insert((int)BorderV[i]);

      for (size_t i = 0; i < CornerV.size(); i++) {
        if (BordeSet.count(CornerV[i]) == 0)
          continue;
        FixedV.push_back(CornerV[i]);
      }
    }

    std::set<int> FixedSet(FixedV.begin(), FixedV.end());
    // std::sort(FixedV.begin(), FixedV.end());
    // FixedV.erase(std::unique(FixedV.begin(), FixedV.end()), FixedV.end());

    std::cout << "Num Border:" << BorderV.size() << std::endl;

    std::vector<std::pair<int, int>> Features;
    for (size_t i = 0; i < Connectivity.size(); i++)
      for (size_t j = 0; j < 3; j++) {
        int IndexV0 = Connectivity[i][j];
        int IndexV1 = Connectivity[i][(j + 1) % 3];
        Geo::Point3<ScalarType> P0 = VertPos[IndexV0];
        Geo::Point3<ScalarType> P1 = VertPos[IndexV1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> key(
            std::min(P0, P1), std::max(P0, P1));
        if (DevCond.TargetFeatures3D.count(key) == 0)
          continue;
        std::pair<int, int> Key(std::min(IndexV0, IndexV1),
                                std::max(IndexV0, IndexV1));
        Features.push_back(Key);
      }
    std::cout << "Num Features:" << Features.size() << std::endl;

    std::map<Geo::Point3<ScalarType>, int> PosToIdx;
    for (size_t j = 0; j < DevCond.TargetPos3D.size(); j++)
      PosToIdx[DevCond.TargetPos3D[j]] = j;

    for (size_t i = 0; i < VertPos.size(); i++) {
      int IndexV = PosToIdx[VertPos[i]];
      if (FixedSet.count(i))
        continue;
      VertPos[i] = SolvedVertPos[IndexV];
    }
    Geo::Local_Param_Smooth<ScalarType>::UVSmoothParam UVP;
    UVP.FeatureLines = Features;
    // UVP.Steps = 10;
    //  Sort the vector

    std::cout << "TO BE FIXED:" << FixedSet.size() << std::endl;
    UVP.Fixed = FixedV;
    // positions and normals before the smoothing, to undo the folds
    std::vector<Geo::Point3<ScalarType>> RestVertPos = VertPos;
    std::vector<Geo::Point3<ScalarType>> RestFaceN, RestVertN;
    Geo::ComputeNormals<ScalarType>(RestVertPos, Connectivity, RestFaceN,
                                    RestVertN);
    Geo::Local_Param_Smooth<ScalarType>::Smooth(VertPos, Connectivity, UVP);
    // the smoothing must not fold triangles (the patches would not be
    // parametrizable anymore in the next step): the folded faces go back to
    // their position before the smoothing
    Geo::Local_Param_Smooth<ScalarType>::UnfoldIfNeeded(
        RestVertPos, Connectivity, RestFaceN, VertPos);
    // std::vector<int> FixedVert;
    // SmoothU(VertPos,Connectivity,5,FixedVert,Features);
    // WriteOBJ("test_0.obj",SolvedVertPos,SolvedFaces);
    // WriteOBJ("test_1.obj",VertPos,Connectivity);

    // exit(0);
    // VertPos = SolvedVertPos;
    // WriteOBJ("test_0.obj",SolvedVertPos,SolvedFaces);
    // WriteOBJ("test_1.obj",VertPos,Connectivity);

    // exit(0);
    DevCond.UpdateSubPatchPosFrom(PatchM, VertPos);
    // add a smooth step
  }
  VertPos = SavedVertPos;
  DevCond.UpdateSubPatchPosFrom(PatchM, VertPos);
  DevCond.keep_unparam_patches = true;
}

void IterativeReupdateDevelopFromScratchCluster(int iteN = 3,
                                                bool FixAllBorder = false,
                                                bool FixAllCorner = false,
                                                bool FixBorderCorner = true) {
  std::vector<Geo::Point3<ScalarType>> SavedVertPos = VertPos;
  for (size_t i = 0; i < iteN; i++) {
    std::cout << "STEP: " << i << std::endl;
    // std::cout<<"Size0:"<<VertPos.size()<<std::endl;
    // std::cout<<"Size1:"<<SolvedVertPos.size()<<std::endl;

    std::vector<std::vector<int>> ClusterCorners;

    Geo::ClusterOperations<ScalarType>::FindCorners(
        SolvedVertPos, SolvedFaces, ClusterFaces, ClusterCorners);

    std::set<Geo::Point3<ScalarType>> CornerPos;
    for (size_t i = 0; i < ClusterCorners.size(); i++)
      for (size_t j = 0; j < ClusterCorners[i].size(); j++)
        CornerPos.insert(SolvedVertPos[ClusterCorners[i][j]]);

    std::cout << "There are " << CornerPos.size() << " corners" << std::endl;

    // ReupdateDevelopFromScratch(true);
    DevCond.UpdateAllPatchesFromFaceIdx(ClusterFaces, CornerPos);

    // // get the border
    // std::vector<bool> IsB;
    // Geo::getBorderVert(Connectivity, IsB);

    std::vector<int> FixedV;

    std::vector<size_t> BorderV;
    Geo::getBorderVert(Connectivity, BorderV);

    std::vector<int> CornerV;
    Geo::ClusterOperations<ScalarType>::FindCorners(SolvedVertPos, SolvedFaces,
                                                    ClusterFaces, CornerV);
    // PatchM.GetAllCorners(CornerV);

    if (FixAllBorder)
      for (size_t i = 0; i < BorderV.size(); i++)
        FixedV.push_back(BorderV[i]);

    if (FixAllCorner)
      FixedV.insert(FixedV.end(), CornerV.begin(), CornerV.end());

    if (FixBorderCorner) {
      std::set<int> BordeSet;
      for (size_t i = 0; i < BorderV.size(); i++)
        BordeSet.insert((int)BorderV[i]);

      for (size_t i = 0; i < CornerV.size(); i++) {
        if (BordeSet.count(CornerV[i]) == 0)
          continue;
        FixedV.push_back(CornerV[i]);
      }
    }

    std::set<int> FixedSet(FixedV.begin(), FixedV.end());
    // std::sort(FixedV.begin(), FixedV.end());
    // FixedV.erase(std::unique(FixedV.begin(), FixedV.end()), FixedV.end());

    std::cout << "Num Border:" << BorderV.size() << std::endl;

    std::vector<std::pair<int, int>> Features;
    for (size_t i = 0; i < Connectivity.size(); i++)
      for (size_t j = 0; j < 3; j++) {
        int IndexV0 = Connectivity[i][j];
        int IndexV1 = Connectivity[i][(j + 1) % 3];
        Geo::Point3<ScalarType> P0 = VertPos[IndexV0];
        Geo::Point3<ScalarType> P1 = VertPos[IndexV1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> key(
            std::min(P0, P1), std::max(P0, P1));
        if (DevCond.TargetFeatures3D.count(key) == 0)
          continue;
        std::pair<int, int> Key(std::min(IndexV0, IndexV1),
                                std::max(IndexV0, IndexV1));
        Features.push_back(Key);
      }
    std::cout << "Num Features:" << Features.size() << std::endl;

    std::map<Geo::Point3<ScalarType>, int> PosToIdx;
    for (size_t j = 0; j < DevCond.TargetPos3D.size(); j++)
      PosToIdx[DevCond.TargetPos3D[j]] = j;

    for (size_t i = 0; i < VertPos.size(); i++) {
      int IndexV = PosToIdx[VertPos[i]];
      if (FixedSet.count(i))
        continue;
      VertPos[i] = SolvedVertPos[IndexV];
    }
    Geo::Local_Param_Smooth<ScalarType>::UVSmoothParam UVP;
    UVP.FeatureLines = Features;
    // UVP.Steps = 10;
    //  Sort the vector

    std::cout << "TO BE FIXED:" << FixedSet.size() << std::endl;
    UVP.Fixed = FixedV;
    // positions and normals before the smoothing, to undo the folds
    std::vector<Geo::Point3<ScalarType>> RestVertPos = VertPos;
    std::vector<Geo::Point3<ScalarType>> RestFaceN, RestVertN;
    Geo::ComputeNormals<ScalarType>(RestVertPos, Connectivity, RestFaceN,
                                    RestVertN);
    Geo::Local_Param_Smooth<ScalarType>::Smooth(VertPos, Connectivity, UVP);
    // the smoothing must not fold triangles (the patches would not be
    // parametrizable anymore in the next step): the folded faces go back to
    // their position before the smoothing
    Geo::Local_Param_Smooth<ScalarType>::UnfoldIfNeeded(
        RestVertPos, Connectivity, RestFaceN, VertPos);
    // std::vector<int> FixedVert;
    // SmoothU(VertPos,Connectivity,5,FixedVert,Features);
    // WriteOBJ("test_0.obj",SolvedVertPos,SolvedFaces);
    // WriteOBJ("test_1.obj",VertPos,Connectivity);

    // exit(0);
    // VertPos = SolvedVertPos;
    // WriteOBJ("test_0.obj",SolvedVertPos,SolvedFaces);
    // WriteOBJ("test_1.obj",VertPos,Connectivity);

    // exit(0);
    DevCond.UpdateSubPatchPosFrom(PatchM, VertPos);
    // add a smooth step
  }
  VertPos = SavedVertPos;
  DevCond.UpdateSubPatchPosFrom(PatchM, VertPos);
  DevCond.keep_unparam_patches = true;
}

// reproject on the surface during the final smoothing of the decomposition
bool SmoothReproject = true;

void SmoothPaths() {
  Geo::Local_Param_Smooth<ScalarType>::UVSmoothParam UVP;
  std::vector<std::vector<int>> VertPaths;
  PathSampl.GetVertexSelectedPaths(VertPaths);

  for (size_t i = 0; i < VertPaths.size(); i++) {
    if (VertPaths[i].size() == 0)
      continue;
    for (int j = 0; j < (int)VertPaths[i].size() - 1; j++) {
      int IndexV0 = VertPaths[i][j];
      int IndexV1 = VertPaths[i][j + 1];
      std::pair<int, int> key(std::min(IndexV0, IndexV1),
                              std::max(IndexV0, IndexV1));
      UVP.FeatureLines.push_back(key);
    }
  }
  UVP.Steps = smooth_steps;
  // with the symmetry the vertices on the symmetry line must stay on the
  // plane: as border vertices they were smoothed along the border and moved
  // off the plane, so the mirrored half did not match anymore (the symmetry
  // line was broken and the patches merged across it)
  if (Symmetrize)
    for (size_t i = 0; i < SplittedSeqV.size(); i++)
      UVP.Fixed.insert(UVP.Fixed.end(), SplittedSeqV[i].begin(),
                       SplittedSeqV[i].end());
  // reprojection on the mesh before the smoothing (library option of
  // Local_Param_Smooth): the paths become smooth but stay on the surface, so
  // the developable approximates the real shape and not a smoothed one; the
  // mesh border is a reprojection feature (its vertices slide on it)
  std::vector<Geo::Point3<ScalarType>> SmoothRefPos = VertPos;
  std::vector<std::vector<int>> SmoothRefFaces = Connectivity;
  if (SmoothReproject) {
    std::vector<std::pair<int, int>> BorderE;
    Geo::getBorderEdges(Connectivity, BorderE);
    for (size_t i = 0; i < BorderE.size(); i++)
      BorderE[i] = std::pair<int, int>(std::min(BorderE[i].first, BorderE[i].second),
                                       std::max(BorderE[i].first, BorderE[i].second));
    UVP.FeatureLines.insert(UVP.FeatureLines.end(), BorderE.begin(), BorderE.end());
    UVP.ReprojFeatureLines = BorderE;
    UVP.ReprojVert = &SmoothRefPos;
    UVP.ReprojFaces = &SmoothRefFaces;
    UVP.ReprojStep = 1;
  }
  Geo::Local_Param_Smooth<ScalarType>::Smooth(VertPos, Connectivity, UVP);

  //    //update cross F poistion
  //    for (size_t i=0;i<VertCurv.size();i++)
  //        VertCurv[i].Pos=VertPos[i];

  AdaptFieldToMesh(VertPos, Connectivity, VertCurv, FaceCurv);

  PatchM.UpdateSubPatchPos();
  PatchM.InitVisualCornersEdges();
}

void InitPatches() {
  PatchM.Init();
  InitConditions();
  PDeco.UpdateAllUnsolvedPatches();
}

void LoadMesh(const std::string &path) {
  //    oss<<"Loading "<<path.c_str()<<std::endl;
  loadedMesh = LoadOBJ(path, VertPos, Connectivity, true);
  if (loadedMesh) {
    std::cout << "Loaded " << Connectivity.size() << " faces " << VertPos.size()
              << " vertices" << std::endl;
    MeshBox.Init(VertPos);
    ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);
    Geo::getFFAdjacency(Connectivity, NextF, NextE);
    MaxDevErr = 0.025;
    // std::cout<<"FNorm 0 "<<FaceNormals.size()<<std::endl;
  } else
    std::cout << "Mesh not loaded" << std::endl;

  SolvedVertPos = VertPos;
  SolvedFaces = Connectivity;
  NextFSolved = NextF;
  NextESolved = NextE;
  FaceNormalsSolved = FaceNormals;
  VertNormalsSolved = VertNormals;
  SolvedFacesColor = std::vector<Geo::Point3<ScalarType>>(
      SolvedFaces.size(), Geo::Point3<ScalarType>(0.8, 0.8, 0.8));
  UpdateColor();
  PDeco.dynamic_smooth = true;
  PDeco.progress_every = ProgressEvery;
  PDeco.relax_paths = RelaxPaths;
  PDeco.dynamics_smooth_steps = DynSmoothSteps;
  // PDeco.local_update_rings = LocalUpdateRings;
  // PDeco.early_reject_conditions = EarlyRejectConditions;
  // the region of the global update is decided by the condition
  DevCond.GlobalRings = LocalUpdateRings;

  InitSymmetryPlane();

#ifdef COMPARE
  LoadOBJ(ComparePath, ComparePos, CompareFaces, true);
  ScalarType BorderL = BorderLenght<ScalarType>(ComparePos, CompareFaces);
  std::cout << "*** BORDER LENGHT " << BorderL << " ***" << std::endl;
  ComputeNormals(ComparePos, CompareFaces, FaceNormalsCompare,
                 VertNormalsCompare);
  Geo::getFFAdjacency(CompareFaces, NextFCompare, NextECompare);
#endif
}

void LoadField(const std::string &path) {
  // std::cout<<"Loading Field"<<path.c_str()<<std::endl;
  has_cross_field = ReadField(VertPos, Connectivity, path, VertCurv, FaceCurv);
  if (VertCurv.size() == 0) {
    SetVertCrossFromFace(VertPos, Connectivity, VertNormals, FaceCurv,
                         VertCurv);
    InitCrossFieldQualityAsAnisotropy<ScalarType>(VertCurv);
  }
  if (FaceCurv.size() == 0) {
    SetFaceCrossVectorFromVert(Connectivity, FaceNormals, VertCurv, FaceCurv);
    InitCrossFieldQualityAsAnisotropy<ScalarType>(FaceCurv);
  }
  if (has_cross_field) {
    std::cout << "Loaded Field" << std::endl;
    showCross = true;
    showSing = true;

    Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCrossVert,
                                          maxQCrossVert);
    GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE,
                         SingIndex, SingValue);
    PatchM.SetSingularities(SingIndex, SingValue);
  } else
    std::cout << "Field not loaded" << std::endl;
}

static void glfw_error_callback(int error, const char *description) {
  fprintf(stderr, "Glfw Error %d: %s\n", error, description);
}

static void cursor_position_callback(GLFWwindow *window, double xpos,
                                     double ypos) {
  if (ImGui::GetIO().WantCaptureMouse)
    return;

  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);
  float xscale, yscale;
  glfwGetWindowContentScale(window, &xscale, &yscale);
  xpos *= xscale;
  ypos *= yscale;
  ypos = (display_h)-ypos;

  if (!ShowUV)
    trackball.MouseMove((int)xpos, (int)ypos);
  else
    trackballUV.MouseMove((int)xpos, (int)ypos);
}

void mouse_button_callback(GLFWwindow *window, int button, int action,
                           int mods) {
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

  if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
    if (!ShowUV)
      trackball.MouseDown((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
    else {
      trackballUV.ButtonDown(UI::OrbitBall::KEY_CTRL);
      trackballUV.MouseDown((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
    }
  }
  if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE) {
    if (!ShowUV)
      trackball.MouseUp((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
    else {
      trackballUV.ButtonUp(UI::OrbitBall::KEY_CTRL);
      trackballUV.MouseUp((int)xpos, (int)ypos, UI::OrbitBall::BUTTON_LEFT);
    }
  }

  //    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
  //        trackball.MouseDown((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);

  //    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
  //        trackball.MouseUp((int)xpos,(int)ypos,UI::OrbitBall::BUTTON_LEFT);
}

void scroll_callback(GLFWwindow *window, double xoffset, double yoffset) {
  (void)window;
  (void)xoffset;
  // trackball.MouseWheel(yoffset);
  if (!ShowUV)
    trackball.MouseWheel(yoffset);
  else
    trackballUV.MouseWheel(yoffset);
}

void key_callback(GLFWwindow *window, int key, int scancode, int action,
                  int mods) {
  (void)window;
  (void)scancode;
  (void)mods;

  if (key == GLFW_KEY_LEFT_CONTROL && action == GLFW_PRESS)
    trackball.ButtonDown(UI::OrbitBall::KEY_CTRL);
  if (key == GLFW_KEY_LEFT_CONTROL && action == GLFW_RELEASE)
    trackball.ButtonUp(UI::OrbitBall::KEY_CTRL);
}

void InitGLFW_Window() {
  if (!glfwInit()) {
    // std::cout<<"Error Initializing GLFW"<<std::endl;
    exit(0);
  }
  // return 1;

  window = glfwCreateWindow(1280, 720, "Fabricable Discretized Ruled Surfaces",
                            NULL, NULL);
  // if (window == NULL)
  //     return 1;
  if (window == NULL) {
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

void InitIMGui() {
  // Setup Dear ImGui context
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO &io = ImGui::GetIO();
  (void)io;
  // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable
  // Keyboard Controls

  // Setup Dear ImGui style
  ImGui::StyleColorsClassic();

  // Setup Platform/Renderer backends
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL2_Init();
}

void SetRenderBar() {
  ImGui::Begin("Render", NULL, ImGuiWindowFlags_AlwaysAutoResize);

  bool HasRuled = (RemeshedSolvedFaces.size() > 0);
  bool HasUV = HasUVMapping && HasRuled;
  if ((ViewMode == 1) && (!HasRuled))
    ViewMode = 0;
  if ((ViewMode == 2) && (!HasUV))
    ViewMode = (HasRuled ? 1 : 0);

  ImGui::RadioButton("Initial Mesh", &ViewMode, 0);
  ImGui::BeginDisabled(!HasRuled);
  ImGui::RadioButton("Ruled Surface", &ViewMode, 1);
  ImGui::EndDisabled();
  ImGui::BeginDisabled(!HasUV);
  ImGui::RadioButton("UV Arrangement", &ViewMode, 2);
  ImGui::EndDisabled();
  ImGui::Separator();

  if (ViewMode == 0) {
    static const char *itemsDrawMode[] = {"Smooth", "Flat", "Smooth Wire",
                                          "Flat Wire"};
    ImGui::SetNextItemWidth(120);
    ImGui::Combo("Shading", &DrawMode, itemsDrawMode,
                 IM_ARRAYSIZE(itemsDrawMode));
    // patch coloring (Match Sing and Developability removed: no singularity
    // matching here, and the ruled surface is always developable)
    static const char *itemsColor[] = {"Uniform", "By Patch", "If Disk",
                                       "Valence", "Unsolved", "Geometric Err"};
    static const int itemsColorIdx[] = {0, 1, 2, 3, 5, 6};
    int ColSel = 0;
    for (int i = 0; i < IM_ARRAYSIZE(itemsColorIdx); i++)
      if (itemsColorIdx[i] == CurrCol)
        ColSel = i;
    ImGui::SetNextItemWidth(120);
    if (ImGui::Combo("Color", &ColSel, itemsColor, IM_ARRAYSIZE(itemsColor)))
      CurrCol = itemsColorIdx[ColSel];
    if (CurrCol != OldCol) {
      UpdateColor();
      OldCol = CurrCol;
    }
    if (CurrCol == 6) {
      float Value = HausdorffScale;
      ImGui::SetNextItemWidth(120);
      ImGui::SliderFloat("Error", &Value, 0.005f, 0.1f);
      HausdorffScale = (ScalarType)Value;
      if (ImGui::IsItemDeactivatedAfterEdit())
        UpdateColor();
    }
    if (has_cross_field) {
      ImGui::Checkbox("Show Field", &ShowField);
      ImGui::SameLine();
      ImGui::Checkbox("Show Singularities", &ShowSingularities);
    }
    if (has_init_patches)
      ImGui::Checkbox("Show Corners", &DrawCorners);
    if (Symmetrize)
      ImGui::Checkbox("Show Symmetry Plane", &ShowSymmPlane);
  } else {
    static const char *itemsRuledCol[] = {"Uniform", "By Patch",
                                          "Distance to Mesh"};
    ImGui::SetNextItemWidth(140);
    ImGui::Combo("Color", &RuledCol, itemsRuledCol,
                 IM_ARRAYSIZE(itemsRuledCol));
    if (RuledCol == 2) {
      float Value = HausdorffScale;
      ImGui::SetNextItemWidth(120);
      ImGui::SliderFloat("Max Distance", &Value, 0.005f, 0.1f);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("red at this distance (x bbox diagonal)");
      HausdorffScale = (ScalarType)Value;
      if (ImGui::IsItemDeactivatedAfterEdit())
        OldRuledCol = -1;
    }
    if ((RuledCol != OldRuledCol) ||
        (RemeshedFacesColor.size() != RemeshedSolvedFaces.size()))
      UpdateRuledColor();
    ImGui::Checkbox("Show Rulings", &ShowRulings);
  }

  // previous version (Show Patch Sides, Debug header)
  // if (ViewMode == 0) {
  // static const char *itemsDrawMode[] = {"Smooth", "Flat", "Smooth Wire",
  // "Flat Wire"};
  // ImGui::SetNextItemWidth(120);
  // ImGui::Combo("Shading", &DrawMode, itemsDrawMode,
  // IM_ARRAYSIZE(itemsDrawMode));
  // if (has_cross_field)
  // ImGui::Checkbox("Show Field", &ShowField);
  // if (has_init_patches)
  // ImGui::Checkbox("Show Patch Sides", &ShowPatchSides);
  // } else
  // ImGui::Checkbox("Show Rulings", &ShowRulings);

  // // the debug drawings (closed by default)
  // if (ImGui::CollapsingHeader("Debug")) {
  // ImGui::Checkbox("Draw Corners", &DrawCorners);
  // ImGui::Checkbox("Draw Graph Paths", &DrawSelectedPaths);
  // ImGui::Checkbox("Draw Candidates", &DrawCandidates);
  // ImGui::Checkbox("Draw Exit Node", &DrawExitNode);
  // ImGui::Checkbox("Draw Tangent Node", &DrawTangentNode);
  // ImGui::Checkbox("Draw Refined Meshing", &showRefined);
  // ImGui::Checkbox("Rest Shape", &RestShape);
  // static const char *itemsShape[] = {
  // "Uniform",    "By Patch", "if Disk",       "Valence",
  // "Match Sing", "Unsolved", "Geometric Err", "Developability"};
  // ImGui::SetNextItemWidth(120);
  // ImGui::Combo("Color Patches", &CurrCol, itemsShape,
  // IM_ARRAYSIZE(itemsShape));
  // if (CurrCol != OldCol) {
  // UpdateColor();
  // OldCol = CurrCol;
  // }
  // if (CurrCol == 6) {
  // float Value = HausdorffScale;
  // ImGui::SliderFloat("Error", &Value, 0.005f, 0.1f);
  // HausdorffScale = (ScalarType)Value;
  // if (ImGui::IsItemDeactivatedAfterEdit())
  // UpdateColor();
  // }
  // if (CurrCol == 7) {
  // float Value = DevelMaxV;
  // ImGui::SliderFloat("Max Dist", &Value, 0.005f, 0.1f);
  // DevelMaxV = (ScalarType)Value;
  // if (ImGui::IsItemDeactivatedAfterEdit())
  // UpdateColor();
  // }
  // }
  ImGui::End();

  // the drawing flags from the view
  showMesh = (ViewMode == 0);
  showRemeshedDevelopable = (ViewMode == 1);
  ShowUV = (ViewMode == 2);
  showInitialMeshing = false;
  showDevelopableConstraints = (ViewMode != 0) && ShowRulings;
  showCross = (ViewMode == 0) && ShowField;
  // showSing = (ViewMode == 0) && ShowField;
  showSing = (ViewMode == 0) && ShowSingularities;
  // DrawSides = (ViewMode == 0) && ShowPatchSides && has_init_patches;
  DrawSides = false;
  // the other debug drawings are not used anymore
  DrawSelectedPaths = false;
  DrawCandidates = false;
  DrawExitNode = false;
  DrawTangentNode = false;
  RestShape = false;
  if (ViewMode != 0)
    showRefined = false;
}

// previous Render window
// void SetRenderBar() {
//   ImGui::Begin(
//       "Render", NULL,
//       ImGuiWindowFlags_AlwaysAutoResize); // Create a window called "Hello,
//                                           // world!" and append into it.

//   static const char *itemsDrawMode[] = {"Smooth", "Flat", "Smooth Wire",
//                                         "Flat Wire"};
//   ImGui::SetNextItemWidth(100);
//   ImGui::Combo("Draw Mode", &DrawMode, itemsDrawMode,
//                IM_ARRAYSIZE(itemsDrawMode));

//   ImGui::Separator();
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "DRAW MESH");

//   ImGui::Checkbox("Show UV", &ShowUV);
//   if (!HasUVMapping)
//     ShowUV = false;

//   ImGui::Checkbox("Rest Shape", &RestShape);

//   ImGui::Checkbox("Draw Mesh", &showMesh);
//   ImGui::Checkbox("Draw Symm Plane", &ShowSymmPlane);

//   ImGui::Checkbox("Draw Cross", &showCross);
//   ImGui::Checkbox("Draw Singularities", &showSing);
//   ImGui::Checkbox("Draw Corners", &DrawCorners);
//   ImGui::Checkbox("Draw Sides", &DrawSides);
//   ImGui::Checkbox("Draw Candidates", &DrawCandidates);

//   ImGui::Separator();
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "DRAW GRAPH");
//   ImGui::Checkbox("Draw Graph Paths", &DrawSelectedPaths);
//   ImGui::Checkbox("Draw Exit Node", &DrawExitNode);
//   ImGui::Checkbox("Draw Tangent Node", &DrawTangentNode);
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "COLOR PATCHES");
//   static const char *itemsShape[] = {
//       "Uniform",    "By Patch", "if Disk",       "Valence",
//       "Match Sing", "Unsolved", "Geometric Err", "Developability"};
//   ImGui::SetNextItemWidth(100);
//   ImGui::Combo("Color Patches", &CurrCol, itemsShape, IM_ARRAYSIZE(itemsShape));
//   if (CurrCol != OldCol) {
//     UpdateColor();
//     OldCol = CurrCol;
//   }
//   if (CurrCol == 6) {
//     float Value = HausdorffScale;
//     ImGui::SliderFloat("Error", &Value, 0.005f, 0.1f);
//     HausdorffScale = (ScalarType)Value;
//     if (ImGui::IsItemDeactivatedAfterEdit())
//       UpdateColor();
//   }
//   if (CurrCol == 7) {
//     float Value = DevelMaxV;
//     ImGui::SliderFloat("Max Dist", &Value, 0.005f, 0.1f);
//     DevelMaxV = (ScalarType)Value;
//     if (ImGui::IsItemDeactivatedAfterEdit())
//       UpdateColor();
//   }
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "DRAW RESULT");
//   ImGui::Checkbox("Draw Initial Rest Meshing", &showInitialMeshing);
//   ImGui::Checkbox("Draw Refined Meshing", &showRefined);
//   ImGui::Checkbox("Draw Remeshed Developable", &showRemeshedDevelopable);
// #ifdef COMPARE
//   ImGui::Checkbox("Draw Compare", &showCompare);
// #endif
//   ImGui::Checkbox("Draw Developable Constraints", &showDevelopableConstraints);

//   if (ImGui::Button("Compute Straingthness")) {

//     DevelopableStatistics<ScalarType>::GetColorByStraightness(
//         DevCond.DData.RefinedSolvedPos3D,
//         DevCond.DData.SolvedDevelopabilityEdges, EdgeCol);
//     //        static void GetColorByStraightness(const
//     //        std::vector<Geo::Point3<ScalarType> > &Pos,
//     //                                       const
//     //                                       std::vector<std::pair<int,int> >
//     //                                       &EdgeIndex,
//     //                                       std::vector<Geo::Point3<ScalarType>
//     //                                       > &EdgeColor, const ScalarType
//     //                                       &MaxVal=0.0001)
//   }
//   ImGui::End();
// }

int Nring = 3;

void InitFieldByCurvature() {
  ComputeCurvatureField<ScalarType>(VertPos, Connectivity, FaceNormals,
                                    VertNormals, VertCurv, FaceCurv, Nring);
  Field::CrossF<ScalarType>::getMinMaxQ(VertCurv, minQCrossVert, maxQCrossVert);
  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);
  has_cross_field = true;
}

// SmoothParam<ScalarType> SParam;
// new library: cross field smoothing parameters renamed to FieldSmoothParam
// (SmoothParam is now the mesh smoothing one)
FieldSmoothParam<ScalarType> SParam;
void SmoothGlobal() {
  if (!has_cross_field)
    return;

  std::vector<Field::CrossF<ScalarType>> OldVCurv = VertCurv;
  std::vector<Field::CrossF<ScalarType>> OldFCurv = FaceCurv;

  SmoothGlobalPolyvector(VertPos, Connectivity, FaceNormals, FaceCurv, SParam);

  if (Rotate45) {
    RotateCrossesByAngle<ScalarType>(FaceCurv, 45);
  }

  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);
  SetVertCrossFromFace(VertPos, Connectivity, VertNormals, FaceCurv, VertCurv);

  RedistributeAnisotropy<ScalarType>(OldVCurv, VertCurv);
  RedistributeAnisotropy<ScalarType>(OldFCurv, FaceCurv);

  InitCrossFieldQualityAsAnisotropy(VertCurv);
  //    InitCrossFieldQualityAsAnisotropy(FaceCurv);

  Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCrossVert, maxQCrossVert);
  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);

  std::cout << "Min Q:" << minQCrossVert << std::endl;
  std::cout << "Max Q:" << maxQCrossVert << std::endl;
}

// Interface values
float TopIntevalFix = (float)SParam.TopIntevalFix;
float GlobalSmoothVal; //=(float)SParam.GlobalSmoothVal;

void SetFieldBar() {
  ImGui::Begin(
      "Field Smoother", NULL,
      ImGuiWindowFlags_AlwaysAutoResize); // Create a window called "Hello,
                                          // world!" and append into it.

  ImGui::SliderInt("Ring", &Nring, 2, 5, "%d", ImGuiSliderFlags_AlwaysClamp);
  if (ImGui::Button("Init By Curvature")) {
    if (loadedMesh)
      InitFieldByCurvature();
  }

  //    if (has_cross_field)
  //    {
  // Create a slider for the float value
  ImGui::SliderFloat("Top Fix", &TopIntevalFix, 0.0f, 0.3f);
  SParam.TopIntevalFix = (ScalarType)TopIntevalFix;

  //       ImGui::SliderFloat("Top Fix",&TopIntevalFix, 0, 0.3,
  //       "%2.f",ImGuiSliderFlags_AlwaysClamp); SParam.TopIntevalFix=
  //       (ScalarType) TopIntevalFix;

  GlobalSmoothVal = (float)SParam.GlobalSmoothVal;
  ImGui::SliderFloat("Smoothness", &GlobalSmoothVal, 50, 500, "%1.f",
                     ImGuiSliderFlags_AlwaysClamp);
  SParam.GlobalSmoothVal = GlobalSmoothVal;

  ImGui::Checkbox("Rotate 45", &Rotate45);

  if (has_cross_field) {
    if (ImGui::Button("Smooth Field")) {
      if (loadedMesh)
        SmoothGlobal();
    }
  }
  ImGui::PushStyleColor(ImGuiCol_Button,
                        ImVec4(0.4f, 0.2f, 0.8f, 1.0f)); // Set button color
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                        ImVec4(0.5f, 0.3f, 0.9f, 1.0f)); // Set hover color
  ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                        ImVec4(0.3f, 0.1f, 0.7f, 1.0f)); // Set pressed color
  ImGui::Separator();
  if (ImGui::Button("Compute Field")) {
    InitFieldByCurvature();
    SmoothGlobal();
  }
  ImGui::PopStyleColor(3); // Pop the three colors we pushed

  // ImGui::SameLine();
  //     }
  ImGui::End();
}

GLint yourTextureID = 0;

void SaveScreenShot(std::string path) {
  GLuint framebuffer;
  glGenFramebuffers(1, &framebuffer);
  glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);

  // Set the dimensions of the framebuffer
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                         yourTextureID, 0);

  // Check framebuffer completeness if needed
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    // Handle framebuffer completeness failure
  }

  // Your rendering code goes here...

  // Unbind the framebuffer
  glBindFramebuffer(GL_FRAMEBUFFER, 0);

  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);

  GLubyte *pixels =
      new GLubyte[display_w * display_h * 3]; // Assuming RGB format

  // Read pixels from the framebuffer
  glReadPixels(0, 0, display_w, display_h, GL_RGB, GL_UNSIGNED_BYTE, pixels);

  // Flip the image vertically
  GLubyte *flippedPixels = new GLubyte[display_w * display_h * 3];
  for (int i = 0; i < display_h; ++i) {
    memcpy(flippedPixels + i * display_w * 3,
           pixels + (display_h - 1 - i) * display_w * 3, display_w * 3);
  }

  // Save the image (example using stb_image_write)
  stbi_write_png(path.c_str(), display_w, display_h, 3, flippedPixels,
                 display_w * 3);

  delete[] pixels;
  delete[] flippedPixels;
}

bool has_screenshot = false;
Geo::Point3<ScalarType> AxisScrShot(0, 0, 1);
ScalarType AngleScrShot = 0;

// // ScalarType currA=0;
// std::vector<Geo::Point3<ScalarType> >
// void DeriveUVRemeshedConstraints()
// {

// }

void GLDrawMeshUV() {
  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);
  glViewport(0, 0, display_w, display_h);
  glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w,
               clear_color.z * clear_color.w, clear_color.w);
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

  trackballUV.GetView();
  trackballUV.Apply();

  GLDraw::glScale(3 / TriMeshBoxUV.Diag());
  GLDraw::glTranslate(-TriMeshBoxUV.Center());

  bool Wire = ((DrawMode == 2) || (DrawMode == 3));
  Wire = false; // UV arrangement: no wireframe
  //    if (showInitialMeshing)
  //    {
  //        GLDraw::GLDrawBorders<ScalarType>(UVSolvedMesh,SolvedFaces,NextFSolved,(ScalarType)10);

  //        GLDraw::DrawUVMesh<ScalarType>(UVSolvedMesh,SolvedFaces,Wire,true,GLDraw::TRTriangle);
  //    }
  //    if (showRefined)
  //    {
  //        GLDraw::GLDrawBorders<ScalarType>(UVSolvedRefinedMesh,DevCond.DData.RefinedFaces,NextFRefinedSolved,(ScalarType)10);
  //        GLDraw::DrawUVMesh<ScalarType>(UVSolvedRefinedMesh,DevCond.DData.RefinedFaces,Wire,true,GLDraw::TRTriangle);
  //    }

  if (showDevelopableConstraints) {
    Geo::Point3<ScalarType> colorLine(0, 0, 0);
    ScalarType ThickL = 2;
    // GLDraw::GLDrawEdges<ScalarType>(UVSolvedRefinedMesh,
    //                                 DevCond.DData.SolvedDevelopabilityEdges,
    //                                 ThickL, colorLine);
    // (the UV of another mesh: see RulingUVPos in ParametrizeSolved)
    GLDraw::GLDrawEdges<ScalarType>(RulingUVPos, RulingUVEdges, ThickL,
                                    colorLine);
  }
  // if (showRemeshedDevelopable) {
  // (the UV view draws always the developed patches)
  {
    // GLDraw::GLDrawBorders<ScalarType>(UVSolvedRefinedMesh,
    //                                   DevCond.DData.RefinedFaces,
    //                                   NextFRefinedSolved, (ScalarType)10);
    // GLDraw::GLDrawBorders<ScalarType>(UVSolvedRemeshedMesh,
    // RemeshedSolvedFaces, NextFRemeshSolved, (ScalarType)10);

    // Geo::Point3<ScalarType> solved_mesh_color(0.4, 0.9, 0.5);
    // GLDraw::glColor(solved_mesh_color);
    // GLDraw::DrawUVMesh<ScalarType>(UVSolvedRefinedMesh,
    //                                DevCond.DData.RefinedFaces, Wire, true,
    //                                GLDraw::TRTriangle);
    // GLDraw::GLDrawBorders<ScalarType>(UVSolvedRemeshedMesh,
    //                                   RemeshedSolvedFaces,
    //                                   NextFRemeshSolved, (ScalarType)10);
    // GLDraw::glColor(Geo::Point3<ScalarType>(0,0,1));
    // GLDraw::DrawUVMesh<ScalarType>(UVSolvedRemeshedMesh, RemeshedSolvedFaces,
    // Wire, true, GLDraw::TRTriangle);
    // (with the lighting on and no normals the patches were not visible:
    // flat color without lighting, border on top)
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_LIGHTING);
    // (DrawUVMesh turns the lighting on: the lit patches were white on the
    // white background) plain flat fill
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0, 1);
    glColor3f(0.7f, 0.85f, 0.95f);
    bool UVFaceCol = (RemeshedFacesColor.size() == RemeshedSolvedFaces.size());
    glBegin(GL_TRIANGLES);
    for (size_t i = 0; i < RemeshedSolvedFaces.size(); i++)
      for (size_t j = 0; j < RemeshedSolvedFaces[i].size(); j++) {
        if (UVFaceCol)
          GLDraw::glColor(RemeshedFacesColor[i]);
        const Geo::Point2<ScalarType> &P =
            UVSolvedRemeshedMesh[RemeshedSolvedFaces[i][j]];
        glVertex3d(P.X, P.Y, 0);
      }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
    GLDraw::glColor(Geo::Point3<ScalarType>(0, 0, 0));
    GLDraw::GLDrawBorders<ScalarType>(UVSolvedRemeshedMesh,
                                      RemeshedSolvedFaces,
                                      NextFRemeshSolved, (ScalarType)3);
    glPopAttrib();
  }
}

int currScrShot = -1;

std::string folderProjectName;

void SaveScreeshotsAndError(std::string AddName) {
  std::string CurrP =
      folderProjectName + "/" + MeshName + "_" + AddName + ".png";
  std::cout << "Saving Screenshot " << CurrP.c_str() << std::endl;
  SaveScreenShot(CurrP);
}

std::vector<Geo::Point3<ScalarType>> RemeshConstraints;

void GLDrawMesh() {
  if (currScrShot == 0) {
    DrawMode = 1;
    showMesh = false;
    showRemeshedDevelopable = true;
    showDevelopableConstraints = true;
  }
  if (currScrShot == 1) {
    DrawMode = 3;
    showMesh = false;
    showRemeshedDevelopable = true;
    showDevelopableConstraints = true;
  }
  if (currScrShot == 2) {
    DrawMode = 3;
    showMesh = false;
    showRemeshedDevelopable = true;
    showDevelopableConstraints = false;
  }
  if (currScrShot == 3) {
    DrawMode = 0;
    showMesh = true;
    CurrCol = 6;
    UpdateColor();
    showRemeshedDevelopable = false;
    showDevelopableConstraints = false;
  }
  int display_w, display_h;
  glfwGetFramebufferSize(window, &display_w, &display_h);
  glViewport(0, 0, display_w, display_h);
  glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w,
               clear_color.z * clear_color.w, clear_color.w);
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

  if (!has_screenshot) {
    trackball.GetView();
    trackball.Apply();
  } else {
    GLDraw::glRotate(AngleScrShot, AxisScrShot);
  }

  // if (showTrackBall)
  //     trackball.DrawPostApply();

  glDisable(GL_CULL_FACE);
  glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
  glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

  //    GLDraw::glRotate(currA,Geo::Point3<ScalarType>(0,1,0));
  //    currA+=0.5;

  GLDraw::glScale(3 / MeshBox.Diag());
  GLDraw::glTranslate(-MeshBox.Center());

  bool Wire = ((DrawMode == 2) || (DrawMode == 3));
  bool SmoothShade = ((DrawMode == 0) || (DrawMode == 2));
  // ruled surface: its own rendering, flat and without wireframe
  if (ViewMode != 0) {
    Wire = false;
    SmoothShade = false;
  }

  if (showInitialMeshing) {
    Geo::Point3<ScalarType> target_mesh_color(0.79, 0.9, 0.87);

    // Geo::Point3<ScalarType> solved_mesh_color(0.7,0.7, 0.7);
    Geo::Point3<ScalarType> solved_mesh_color(0.7, 1.0, 0.8);

    GLDraw::glColor(solved_mesh_color);

    //        if (!RestShape)
    //        {
    ////
    /// GLDraw::GLDrawBorders<ScalarType>(SolvedVertPos,SolvedFaces,NextFSolved,(ScalarType)10);
    //// GLDraw::DrawSurfaceMesh<ScalarType>(SolvedVertPos,SolvedFaces, /
    /// FaceNormalsSolved,VertNormalsSolved, /
    /// true,Wire,SmoothShade,false,GLDraw::TRTriangle,&SolvedFacesColor);//&SolvedFacesColor);
    //        }
    //        else
    //        {

    GLDraw::GLDrawBorders<ScalarType>(SolvedVertPos, SolvedFaces, NextFSolved,
                                      (ScalarType)10);

    GLDraw::DrawSurfaceMesh<ScalarType>(
        SolvedVertPos, SolvedFaces, FaceNormalsSolved, VertNormalsSolved, true,
        Wire, SmoothShade, false, GLDraw::TRTriangle,
        &SolvedFacesColor); //&SolvedFacesColor);
    //}
    glPopAttrib();
  }

#ifdef COMPARE
  if (showCompare) {

    // Geo::Point3<ScalarType> solved_mesh_color(0.7,0.7, 0.7);
    Geo::Point3<ScalarType> solved_mesh_color(0.7, 1.0, 0.8);

    GLDraw::glColor(solved_mesh_color);

    GLDraw::GLDrawBorders<ScalarType>(ComparePos, CompareFaces, NextFCompare,
                                      (ScalarType)10);
    GLDraw::DrawSurfaceMesh<ScalarType>(
        ComparePos, CompareFaces, FaceNormalsCompare, VertNormalsCompare, true,
        false, false, false, GLDraw::TRTriangle); //&SolvedFacesColor);
  }
#endif
  if (showRefined) {
    Geo::Point3<ScalarType> target_mesh_color(0.79, 0.9, 0.87);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);

    GLfloat light_specular[] = {1.0f, 1.0f, 1.0f, 1.0f};
    glLightfv(GL_LIGHT0, GL_SPECULAR, light_specular);

    // Set up material properties
    GLfloat material_specular[] = {1.0f, 1.0f, 1.0f, 1.0f};
    GLfloat shininess = 10.0f;
    glMaterialfv(GL_FRONT, GL_SPECULAR, material_specular);
    glMaterialf(GL_FRONT, GL_SHININESS, shininess);

    Geo::Point3<ScalarType> solved_mesh_color(0.4, 0.9, 0.5);
    GLDraw::glColor(solved_mesh_color);

    if (!RestShape) {
      GLDraw::GLDrawBorders<ScalarType>(DevCond.DData.RefinedSolvedPos3D,
                                        DevCond.DData.RefinedFaces,
                                        NextFRefinedSolved, (ScalarType)10);

      GLDraw::DrawSurfaceMesh<ScalarType>(
          DevCond.DData.RefinedSolvedPos3D, DevCond.DData.RefinedFaces,
          FaceNormalsRefinedSolved, VertNormalsRefinedSolved, true, Wire,
          SmoothShade, false, GLDraw::TRTriangle,
          &RefinedFacesColor); //&SolvedFacesColor);
    } else {
      GLDraw::GLDrawBorders<ScalarType>(DevCond.DData.RefinedTargetPos3D,
                                        DevCond.DData.RefinedFaces,
                                        NextFRefinedSolved, (ScalarType)10);

      GLDraw::DrawSurfaceMesh<ScalarType>(
          DevCond.DData.RefinedTargetPos3D, DevCond.DData.RefinedFaces,
          FaceNormalsRefinedTarget, VertNormalsRefinedTarget, true, Wire,
          SmoothShade, false, GLDraw::TRTriangle,
          &RefinedFacesColor); //&SolvedFacesColor);
    }
    glPopAttrib();
  }

  if (showRemeshedDevelopable) {
    Geo::Point3<ScalarType> target_mesh_color(0.79, 0.9, 0.87);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);

    GLfloat light_specular[] = {1.0f, 1.0f, 1.0f, 1.0f};
    glLightfv(GL_LIGHT0, GL_SPECULAR, light_specular);

    // Set up material properties
    GLfloat material_specular[] = {1.0f, 1.0f, 1.0f, 1.0f};
    GLfloat shininess = 10.0f;
    glMaterialfv(GL_FRONT, GL_SPECULAR, material_specular);
    glMaterialf(GL_FRONT, GL_SHININESS, shininess);

    Geo::Point3<ScalarType> solved_mesh_color(0.4, 0.9, 0.5);
    GLDraw::glColor(solved_mesh_color);

    GLDraw::GLDrawBorders<ScalarType>(RemeshedSolvedVertPos,
                                      RemeshedSolvedFaces, NextFRemeshSolved,
                                      (ScalarType)10);

    GLDraw::glColor(solved_mesh_color);

    GLDraw::DrawSurfaceMesh<ScalarType>(
        RemeshedSolvedVertPos, RemeshedSolvedFaces, FaceNormalsRemeshedSolved,
        VertNormalsRemeshedSolved, true, Wire, SmoothShade, false,
        GLDraw::TRTriangle, &RemeshedFacesColor); //&SolvedFacesColor);
    glPopAttrib();
  }

  if (showDevelopableConstraints) {
    Geo::Point3<ScalarType> colorLine(0, 0, 0);
    ScalarType ThickL = 2;
    if (Wire) {
      colorLine = Geo::Point3<ScalarType>(0, 0, 0);
      ThickL = 4;
    }
    if (!RestShape) {
      if (EdgeCol.size() == DevCond.DData.SolvedDevelopabilityEdges.size())
        GLDraw::GLDrawEdges<ScalarType>(DevCond.DData.RefinedSolvedPos3D,
                                        DevCond.DData.SolvedDevelopabilityEdges,
                                        6, EdgeCol);
      else
        GLDraw::GLDrawEdges<ScalarType>(DevCond.DData.RefinedSolvedPos3D,
                                        DevCond.DData.SolvedDevelopabilityEdges,
                                        ThickL, colorLine);
    } else {
      if (EdgeCol.size() == DevCond.DData.SolvedDevelopabilityEdges.size())
        GLDraw::GLDrawEdges<ScalarType>(DevCond.DData.RefinedTargetPos3D,
                                        DevCond.DData.SolvedDevelopabilityEdges,
                                        6, EdgeCol);
      else
        GLDraw::GLDrawEdges<ScalarType>(DevCond.DData.RefinedTargetPos3D,
                                        DevCond.DData.SolvedDevelopabilityEdges,
                                        ThickL, colorLine);
    }
  }

  // GLDraw::DrawPoints(RemeshConstraints);

  if (showMesh) {
    // glColor4f(mesh_color.x * mesh_color.w, mesh_color.y * mesh_color.w,
    // mesh_color.z * mesh_color.w, mesh_color.w);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glLineWidth(line_thick);
    // GLDraw::DrawSurfaceMesh<ScalarType>(VertPos, Connectivity, FaceNormals,
    // VertNormals, true, false, true,
    //                                     (showInitialMeshing || showRefined),
    //                                     GLDraw::TRTriangle, &FaceCol);

    GLDraw::GLDrawBorders<ScalarType>(VertPos,
                                      Connectivity, NextF,
                                      (ScalarType)10);

    GLDraw::DrawSurfaceMesh<ScalarType>(
        VertPos, Connectivity, FaceNormals, VertNormals, true, Wire, true,
        (showInitialMeshing || showRefined), GLDraw::TRTriangle, &FaceCol);

    GLDraw::GLDrawEdges<ScalarType>(VertPos, PatchBoundaries, 10);

    glPopAttrib();
  }

  if (has_cross_field) {
    ScalarType scaleVal = MeshBox.Diag() * (ScalarType)0.02;
    if (showCross)
      // GLDraw::DrawCrossFields<ScalarType>(VertCurv,scaleVal,maxQCrossVert,minQCrossVert);
      GLDraw::DrawCrossFields<ScalarType>(FaceCurv, scaleVal, maxQCrossVert,
                                          minQCrossVert);

    if (showSing)
      GLDraw::DrawSingularity<ScalarType>(VertPos, SingIndex, SingValue);
  }

  // GLGraphDraw::GLCrossFieldGraph<ScalarType>::DrawNodes(TGraph,VertCurv,PathN,MeshBox.Diag()*0.005);

  if (DrawSelectedPaths) {
    GLGraphDraw::GLCrossFieldGraph<ScalarType>::PathDrawParam PDParam;
    PDParam.DrawPath = true;
    GLGraphDraw::GLCrossFieldGraph<ScalarType>::DrawPaths(
        TGraph, VertCurv, PathSampl.SelectedPaths, MeshBox.Diag() * 0.005,
        PDParam, PathColors);
    // PDParam.DrawPath=false;
  }

  // if (DrawCorners)
  if (DrawCorners && (ViewMode == 0)) // corners only in the initial mesh view
    GLGraphDraw::GLDrawPatchData<ScalarType>::DrawCorners(PatchM);

  if (DrawSides)
    GLGraphDraw::GLDrawPatchData<ScalarType>::DrawSides(PatchM);

  if (DrawInitalPos) {
    std::vector<int> StartIDX;
    PathSampl.GetStartingNodes(StartIDX);
    GLDraw::DrawVertices(VertPos, StartIDX);
  }

  if (DrawCandidates)
    GLGraphDraw::GLDrawPatchData<ScalarType>::DrawCandidates(
        PathSampl, MeshBox.Diag() * 0.005);

  // if (ShowSymmPlane)
  if (Symmetrize && ShowSymmPlane && (ViewMode == 0))
    GLDraw::glDrawPlane<ScalarType>(SymmetryPlane, MeshBox.Diag() / 2);

  if (currScrShot == -1)
    return;

  if (currScrShot == 0) {
    SaveScreeshotsAndError(std::string("devel_0"));
    currScrShot++;
    return;
  }
  if (currScrShot == 1) {
    SaveScreeshotsAndError(std::string("devel_1"));
    currScrShot++;
    return;
  }
  if (currScrShot == 2) {
    SaveScreeshotsAndError(std::string("devel_2"));
    currScrShot++;
    return;
  }
  if (currScrShot == 3) {

    SaveScreeshotsAndError(std::string("error"));
    currScrShot = -1;
    return;
  }
}

std::string CurrentTimeStr;

void CreateOutputFolderCluster() {
  folderProjectName = ProjectName;
  if (DecoposeMethod == 1)
    folderProjectName += "_Voro";
  else
    folderProjectName += "_VSA";
  try {
    // Check if the folder already exists
    if (!std::filesystem::exists(folderProjectName)) {
      // Create the folder
      std::filesystem::create_directory(folderProjectName);
      std::cout << "Folder created successfully: " << folderProjectName
                << std::endl;
    } else {
      std::cout << "Folder already exists: " << folderProjectName << std::endl;
    }
  } catch (const std::exception &e) {
    std::cerr << "Error creating folder: " << e.what() << std::endl;
  }
}

void CreateOutputFolder() {
  folderProjectName = ProjectName;

  std::ostringstream oss0;
  oss0 << std::fixed << std::setprecision(3) << MaxDevErr;
  std::string str0 = oss0.str();
  folderProjectName += "_D" + str0;

  std::ostringstream oss1;
  oss1 << std::fixed << std::setprecision(2) << SmoothVal;
  std::string str1 = oss1.str();
  folderProjectName += "_S" + str1;
  if (Symmetrize)
    folderProjectName += "_sym";
  if (PDeco.split_removal)
    folderProjectName += "_split";

  try {
    // Check if the folder already exists
    if (!std::filesystem::exists(folderProjectName)) {
      // Create the folder
      std::filesystem::create_directory(folderProjectName);
      std::cout << "Folder created successfully: " << folderProjectName
                << std::endl;
    } else {
      std::cout << "Folder already exists: " << folderProjectName << std::endl;
    }
  } catch (const std::exception &e) {
    std::cerr << "Error creating folder: " << e.what() << std::endl;
  }
}

void SaveScreenShots() {
  int intervals = 4;
  ScalarType angleInt = (ScalarType)360 / (ScalarType)intervals;

  has_screenshot = true;

  for (int axis = 0; axis < 3; axis++) {
    AxisScrShot = Geo::Point3<ScalarType>(0, 0, 0);
    AxisScrShot.V(axis) = 1;
    for (int curr_int = 0; curr_int < intervals; curr_int++) {
      AngleScrShot = curr_int * angleInt;
      if (!ShowUV)
        GLDrawMesh();
      else
        GLDrawMeshUV();
      //            std::string CurrP=ProjectName;
      //            CurrP=CurrP+CurrentTimeStr+"_"+std::to_string(axis)+"_"+std::to_string(curr_int)+".png";
      std::string CurrP = folderProjectName + "/" + MeshName +
                          std::to_string(axis) + "_" +
                          std::to_string(curr_int) + ".png";

      std::cout << "Saving Screenshot " << CurrP.c_str() << std::endl;
      SaveScreenShot(CurrP);
    }
  }

  has_screenshot = false;
}

void UpdateCurrentDateTimeCompact() {
  // Get the current time point
  auto now = std::chrono::system_clock::now();

  // Convert the time point to a time_t object
  std::time_t currentTime = std::chrono::system_clock::to_time_t(now);

  // Format the time and date
  std::tm timeInfo = *std::localtime(&currentTime);
  std::ostringstream oss;

  // Create a compact string with both time and date
  // oss << std::put_time(&timeInfo, "%Y%m%d_%H%M%S");
  oss << std::put_time(&timeInfo, "%m%d_%H%M");

  CurrentTimeStr = oss.str();
}

void UpdateRemeshConstraints() {
  RemeshConstraints.clear();

  std::vector<bool> IsB;
  Geo::getBorderVert(DevCond.DData.RefinedFaces, IsB);

  // std::vector<int> CornerIdx;
  std::vector<ScalarType> VertAngle;
  ComputePerVertAngleDeg(DevCond.DData.RefinedSolvedPos3D,
                         DevCond.DData.RefinedFaces, VertAngle);

  for (size_t i = 0; i < DevCond.DData.RefinedSolvedPos3D.size(); i++) {
    if (!IsB[i])
      continue;
    if ((VertAngle[i] < 120) || (VertAngle[i] > 300))
      RemeshConstraints.push_back(DevCond.DData.RefinedSolvedPos3D[i]);
  }

  for (size_t i = 0; i < DevCond.DData.SolvedDevelopabilityEdges.size(); i++) {
    int IndexV0 = DevCond.DData.SolvedDevelopabilityEdges[i].first;
    int IndexV1 = DevCond.DData.SolvedDevelopabilityEdges[i].second;
    Geo::Point3<ScalarType> SolvedDevP0 =
        DevCond.DData.RefinedSolvedPos3D[IndexV0];
    Geo::Point3<ScalarType> SolvedDevP1 =
        DevCond.DData.RefinedSolvedPos3D[IndexV1];
    if (IsB[IndexV0])
      RemeshConstraints.push_back(SolvedDevP0);
    if (IsB[IndexV1])
      RemeshConstraints.push_back(SolvedDevP1);
  }
}

ScalarType
GetAverageDistance(const std::vector<Geo::Point3<ScalarType>> &Samples) {
  ScalarType AvgMin = 0;
  for (size_t i = 0; i < Samples.size(); i++) {
    Geo::Point3<ScalarType> S0 = Samples[i];
    ScalarType minD = std::numeric_limits<ScalarType>::max();
    for (size_t j = 0; j < Samples.size(); j++) {
      if (i == j)
        continue;
      Geo::Point3<ScalarType> S1 = Samples[j];
      ScalarType DistN = (S0 - S1).Norm();
      if (DistN > minD)
        continue;
      minD = DistN;
    }
    AvgMin += minD;
  }
  AvgMin /= Samples.size();
  return AvgMin;
}

void SampleBoundV() {
  UpdateRemeshConstraints();
  ScalarType MinD = GetAverageDistance(RemeshConstraints);
  std::vector<bool> IsB;
  Geo::getBorderVert(DevCond.DData.RefinedFaces, IsB);

  for (size_t i = 0; i < DevCond.DData.RefinedSolvedPos3D.size(); i++) {
    if (!IsB[i])
      continue;
    Geo::Point3<ScalarType> P0 = DevCond.DData.RefinedSolvedPos3D[i];
    bool found = false;
    for (size_t j = 0; j < RemeshConstraints.size(); j++) {
      Geo::Point3<ScalarType> P1 = RemeshConstraints[j];
      ScalarType DistN = (P0 - P1).Norm();
      if (DistN < MinD) {
        found = true;
        break;
      }
    }
    if (!found)
      RemeshConstraints.push_back(P0);
  }
}

// void SmoothRefined()
// {
//     // struct UVSmoothParam
//     //     {
//     //         std::vector<int> Fixed;
//     //         std::vector<int> SmoothOnly;
//     //         std::vector<std::pair<int, int>> FeatureLines;
//     //         ScalarType Damp;
//     //         size_t Steps;

//     //         UVSmoothParam()
//     //         {
//     //             Damp = 0.2;
//     //             Steps = 5;
//     //         }
//     //     };
//     Geo::Local_Param_Smooth<ScalarType>::UVSmoothParam UVP;
//     UVP.FeatureLines=DevCond.DData.SolvedDevelopabilityEdges;
//     Geo::Local_Param_Smooth<ScalarType>::SmoothWithInternalBorders(DevCond.DData.RefinedSolvedPos3D,
//                                                                    DevCond.DData.RefinedFaces,false,UVP);
// }

void RemeshWithRuling() {
  // SmoothRefined();
  // SampleBoundV();

  std::cout << "Remesh with Ruling" << std::endl;
  // WriteOBJ("testDeh.obj",DevCond.DData.RefinedSolvedPos3D, DevCond.DData.RefinedFaces);
  // exit(0);
  DevelopableRemesh<ScalarType>::RemeshWithRuling(
      DevCond.DData.RefinedSolvedPos3D, DevCond.DData.RefinedFaces,
      DevCond.DData.SolvedDevelopabilityEdges, RemeshedSolvedVertPos,
      RemeshedSolvedFaces,
      FaceNormalsRemeshedSolved); //, &RemeshConstraints);
  std::cout << "DONE" << std::endl;
  std::vector<Geo::Point3<ScalarType>> FaceNormalsSwap;
  Geo::ComputeNormals(RemeshedSolvedVertPos, RemeshedSolvedFaces,
                      FaceNormalsSwap, VertNormalsRemeshedSolved);
  showInitialMeshing = false;
  showRemeshedDevelopable = true;
  showDevelopableConstraints = true;
  ViewMode = 1; // ruled surface
  ShowField = false;
  Geo::getFFAdjacency(RemeshedSolvedFaces, NextFRemeshSolved,
                      NextERemeshSolved);
  // WriteOBJ("devel_test.obj",RemeshedSolvedVertPos, RemeshedSolvedFaces);
  UpdateColor();
  UpdateRuledColor();
}

bool SaveSetup() {
  // ScalarType SmoothF=SParam.GlobalSmoothVal;
  // bool dynamic_smooth=PDeco.dynamic_smooth;
  // ScalarType devVal=MaxDevErr;
  // std::string pathN=ProjectName+"_setup_"+CurrentTimeStr+std::string(".txt");
  std::string pathN = folderProjectName + "/" + MeshName + "_setup.txt";
  std::ofstream fout(pathN.c_str());
  if (!fout)
    return false;

  fout << "RUNNING:" << commandLine.c_str() << std::endl;
  fout << "max valence:" << MaxSides << std::endl;
  fout << "local solve rings:" << LocalUpdateRings << std::endl;
  fout << "relax paths:" << RelaxPaths << " dyn smooth steps:" << DynSmoothSteps << std::endl;
  fout << "gauss cond:" << gauss_cond << " max:" << MaxGaussCurv << std::endl;
  fout << "field smoothness:" << SParam.GlobalSmoothVal << std::endl;
  fout << "border smooth:" << DevCond.final_smooth_BorderSmooth << std::endl;
  fout << "bending w:" << DevCond.final_smooth_BendingWeight << std::endl;
  fout << "anchor w:" << DevCond.final_smoot_AnchorPointsWeight << std::endl;
  fout << "symmetry:" << Symmetrize << std::endl;
  fout << "finalSplit:" << PDeco.split_removal << std::endl;
  fout << "Running Time:" << floor(elapsed_time) << std::endl;

  fout.close();
  return true;
}

void RefineStep() {
  std::vector<std::pair<int, int>> Features;
  Geo::TracingPreprocess<ScalarType>::RefineCloseSingFaces(
      VertPos, Connectivity, FaceCurv, Features, SingIndex, 1);
  ComputeNormals(VertPos, Connectivity, FaceNormals, VertNormals);
  Geo::getFFAdjacency(Connectivity, NextF, NextE);

  InitCrossFieldQualityAsAnisotropy<ScalarType>(FaceCurv);

  SetVertCrossFromFace(VertPos, Connectivity, VertNormals, FaceCurv, VertCurv);
  InitCrossFieldQualityAsAnisotropy<ScalarType>(VertCurv);

  Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCrossVert, maxQCrossVert);
  GetFaceSingularities(FaceCurv, VertPos, Connectivity, NextF, NextE, SingIndex,
                       SingValue);
  PatchM.SetSingularities(SingIndex, SingValue);

  SolvedVertPos = VertPos;
  SolvedFaces = Connectivity;
  NextFSolved = NextF;
  NextESolved = NextE;
  FaceNormalsSolved = FaceNormals;
  VertNormalsSolved = VertNormals;

  DevCond.Reallocate();
  InitConditions();

  UpdateColorsAfterPathChange();

  SolvedFacesColor = FaceCol;
}

void SaveField() {
  // std::string FinalFieldFilename=ProjectName;
  std::string FinalFieldFilename = folderProjectName + "/" + MeshName;
  FinalFieldFilename.append("_layout.ffield");
  WriteField(FinalFieldFilename.c_str(), VertCurv, FaceCurv);
}
void SaveMesh() {
  // std::string FinalMFilename=ProjectName;
  std::string FinalMFilename = folderProjectName + "/" + MeshName;
  FinalMFilename.append("_layout.obj");
  WriteOBJ(FinalMFilename.c_str(), VertPos, Connectivity);
}

void SaveClusterData() {
  // unify it
  //  VertPos=SolvedVertPos;
  //  Connectivity=SolvedFaces;

  // RemoveDuplicatedVert<ScalarType>(VertPos,Connectivity);
  CreateOutputFolderCluster();
  SaveField();
  SaveMesh();

  std::string patchFilenmne = folderProjectName + "/" + MeshName;
  patchFilenmne.append("_layout.patch");
  Geo::SaveCornerEdges(VertPos, Connectivity, ClusterFaces, patchFilenmne);
  // CreateOutputFolder();
  // SaveSetup();
  // SaveAll();
}

// void BatchProcessCluster() {
//  std::cout << "0 - Init Field By Curvatyre" << std::endl;
//  InitFieldByCurvature();
//  std::cout << "1 - Smoothing Field" << std::endl;
//  SmoothGlobal();

//   SolvedVertPos = VertPos; // OriginalVertPos;
//   SolvedFaces = Connectivity;
//   ClusterFaces.clear();
//   if (DecoposeMethod == 1)
//     Geo::FindVoronoiClusters<ScalarType>(
//         SolvedVertPos, SolvedFaces, ClusterFaces, TargetCl,
//         (ScalarType)EnergyPerc, (ScalarType)BorderL);
//   else
//     Geo::FindVSAClusters<ScalarType>(SolvedVertPos, SolvedFaces,
//     ClusterFaces,
//                                      TargetCl, (ScalarType)EnergyPerc,
//                                      (ScalarType)BorderL);
//   VertPos=SolvedVertPos;
//   Connectivity=SolvedFaces;

//   // save the corners
//   std::vector<std::vector<int>> ClusterCorners;
//   Geo::ClusterOperations<ScalarType>::FindCorners(SolvedVertPos, SolvedFaces,
//                                                   ClusterFaces,
//                                                   ClusterCorners);
//   std::set<Geo::Point3<ScalarType>> CornerPos;
//   for (size_t i = 0; i < ClusterCorners.size(); i++)
//     for (size_t j = 0; j < ClusterCorners[i].size(); j++)
//       CornerPos.insert(SolvedVertPos[ClusterCorners[i][j]]);

//   // then split in different components
//   SplitMeshFromPartitions<ScalarType>(SolvedVertPos, SolvedFaces,
//   ClusterFaces);

//   // // update cluster faces on new connectivity
//   FFConnectedComponenent(SolvedFaces, ClusterFaces);

//   // std::vector<std::vector<int> > ClusterFacesSplit;
//   // FFConnectedComponenent(SolvedFaces, ClusterFacesSplit);

//   Geo::getFFAdjacency(SolvedFaces, NextFSolved, NextESolved);
//   Geo::ComputeNormals(SolvedVertPos, SolvedFaces, FaceNormalsSolved,
//                       VertNormalsSolved);

//   SolvedFacesColor.clear();
//   SolvedFacesColor.resize(SolvedFaces.size(),
//                           Geo::Point3<ScalarType>(0.8, 0.8, 0.8));

//   for (size_t i = 0; i < ClusterFaces.size(); i++) {
//     Geo::Point3<ScalarType> CurrCol =
//         Geo::ScatterColor<ScalarType>(ClusterFaces.size(), i);
//     for (size_t j = 0; j < ClusterFaces[i].size(); j++) {
//       int IndexF = ClusterFaces[i][j];
//       SolvedFacesColor[IndexF] = CurrCol;
//     }

//     showInitialMeshing=true;
//     showMesh=false;
//     showSing = false;
//     showCross = true;
//   }

//   // ScalarType BorderL = BorderLenght(SolvedVertPos, SolvedFaces);
//   // std::cout << "*** BORDER LENGHT " << BorderL << " ***" << std::endl;

//   // //SolvedFacesColor
//   // if (RulingModeFinal == 0)
//   //     DevCond.SType = STStochastic;
//   // else
//   DevCond.SType = STBBorderDist;

//   // // DevCond.writeDebug=false;

//   DevCond.final_smooth = true;
//   DevCond.make_border_consistent = true; //(!Symmetrize);

//   DevCond.Init(MeshBox.Diag() * MaxDevErr, MeshBox.Diag() *
//   opt_ruling_constant * final_ruling_constant);

//   // std::cout << "updated ruling lines" << std::endl;
//   // if (reUpdpatch)
//   //     DevCond.UpdateAllPatches(PatchM);

//   DevCond.UpdateAllPatchesFromFaceIdx(ClusterFaces,CornerPos);

//   // DevCond.writeDebug=true;
//   // bool hasUpd = DevCond.UpdateGlobalData(PatchM);
//   bool hasUpd = DevCond.UpdateGlobalData_2();
//   // std::cout<<"Updated Global"<<std::endl;

//   // // DevCond.make_border_consistent=true;
//   // if (hasUpd)
//   // {
//   //     std::cout << "updated correctly" << std::endl;
//   //     DrawSelectedPaths = false;
//   //     showMesh = false;
//   //     showInitialMeshing = true;
//   //     showRefined = false;
//   //     showDevelopableConstraints = true;
//   // }
//   // else
//   //     std::cout << "NOT updated" << std::endl;

//   // std::cout << "updating developable results" << std::endl;
//   // UpdateDevelopableResult();
//   // std::cout << "DONE" << std::endl;

//   // DevCond.final_smooth = false;
//   // DevCond.make_border_consistent = false;

//   IterativeReupdateDevelopFromScratchCluster();

//   std::cout << "REMESH WITH RULING" << std::endl;

//   RemeshWithRuling();

//   std::cout << "7 - Parametrizing" << std::endl;
//   ParametrizeSolved();

//   //    if (EtractSVG)
//   //    {
//   std::cout << "8 - Updating Colors" << std::endl;
//   UpdateColorsAfterPathChange();
//   //    }

//   showInitialMeshing = false;
//   showRefined = false;
//   showRemeshedDevelopable = true;
//   showDevelopableConstraints = true;
//   showSing = false;
//   showCross = false;
//   DrawMode = 1;

//   //    showDevelopable=true;
//   //    showInitialMeshingConstraints=true;
//   //    showSing=false;
//   //    showCross=false;

//   // Perform some operation or instructions

//   // // Record the end time
//   // auto end_time = std::chrono::high_resolution_clock::now();

//   // // Calculate the elapsed time in milliseconds
//   // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
//   //     end_time - start_time);
//   // elapsed_time = duration.count() / 1000.0; // Convert to milliseconds

//   //std::cout << "Elapsed time: " << elapsed_time << " milliseconds" <<
//   std::endl;

//   has_graph = true;
//   has_init_patches = true;
//   UpdateColor();

//   ScalarType BorderL = BorderLenght(DevCond.DData.RefinedSolvedPos3D,
//                                     DevCond.DData.RefinedFaces);
//   std::cout << "*** BORDER LENGHT " << BorderL << " ***" << std::endl;
// }

void PrintHausdrorff()
{
  ScalarType AvgDist, MaxDist;
  Geo::Hausdorff(VertPos, Connectivity, RemeshedSolvedVertPos,
                 RemeshedSolvedFaces, AvgDist, MaxDist);
  ScalarType ScaleVal = MeshBox.Diag();
  std::cout << "*** AVG Haus Distance Orig to Devel " << 100 * AvgDist / ScaleVal
            << " perc of BB Diag ***" << std::endl;
  std::cout << "*** MAX Haus Distance Orig to Devel " << 100 * MaxDist / ScaleVal
            << " perc of BB Diag ***" << std::endl;
            
  // DevelopCondidionData<ScalarType> DData
  // Geo::Hausdorff(DevCond.DData.RefinedTargetPos3D, DevCond.DData.RefinedFaces,
  //                 VertPos, Connectivity, AvgDist, MaxDist);
  // (that was the target of the last solve, not the developable surface: it
  // measured how much the final iterations moved the target, ~0 with one
  // iteration) the other direction of the distance of the ruled surface
  Geo::Hausdorff(RemeshedSolvedVertPos, RemeshedSolvedFaces, VertPos,
                 Connectivity, AvgDist, MaxDist);
  std::cout << "*** AVG Haus Distance Devel to Orig " << 100 * AvgDist / ScaleVal
            << " perc of BB Diag ***" << std::endl;
  std::cout << "*** MAX Haus Distance Devel to Orig " << 100 * MaxDist / ScaleVal
            << " perc of BB Diag ***" << std::endl;
}


void BatchProcessCluster() {
  ReinitializeData();
  std::cout << "0 - Init Field By Curvatyre" << std::endl;
  InitFieldByCurvature();
  std::cout << "1 - Smoothing Field" << std::endl;
  SmoothGlobal();

  SolvedVertPos = VertPos; // OriginalVertPos;
  SolvedFaces = Connectivity;
  ClusterFaces.clear();
  if (DecoposeMethod == 1)
    Geo::FindVoronoiClusters<ScalarType>(
        SolvedVertPos, SolvedFaces, ClusterFaces, TargetCl,
        (ScalarType)EnergyPerc, (ScalarType)BorderL);
  else
    Geo::FindVSAClusters<ScalarType>(SolvedVertPos, SolvedFaces, ClusterFaces,
                                     TargetCl, (ScalarType)EnergyPerc,
                                     (ScalarType)BorderL);
  VertPos = SolvedVertPos;

  std::vector<std::vector<int>> ClusterCorners;
  Geo::ClusterOperations<ScalarType>::FindCorners(SolvedVertPos, SolvedFaces,
                                                  ClusterFaces, ClusterCorners);
  ScalarType RefDevStep =
      MeshBox.Diag() * opt_ruling_constant * final_ruling_constant;

  DevelopableFromPatches<ScalarType> DevFromP;
  DevFromP.Process(SolvedVertPos, SolvedFaces, ClusterFaces, ClusterCorners,
                   RefDevStep);

  // the initial mesh
  SolvedVertPos = DevFromP.SolvedVertPos;

  // the refined mesh
  DevCond.DData.RefinedFaces = DevFromP.RefinedFaces;
  DevCond.DData.RefinedTargetPos3D = DevFromP.RefinedRestPos;
  DevCond.DData.RefinedSolvedPos3D = DevFromP.RefinedSolvedPos;
  DevCond.DData.SolvedDevelopabilityEdges = DevFromP.SolvedDevelopabilityEdges;

  RemeshedSolvedVertPos = DevFromP.RemeshedSolvedVertPos;
  RemeshedSolvedFaces = DevFromP.RemeshedSolvedFaces;
  FaceNormalsRemeshedSolved = DevFromP.FaceNormalsRemeshedSolved;

  std::vector<Geo::Point3<ScalarType>> FaceNormalsSwap;
  Geo::ComputeNormals(RemeshedSolvedVertPos, RemeshedSolvedFaces,
                      FaceNormalsSwap, VertNormalsRemeshedSolved);
  Geo::getFFAdjacency(RemeshedSolvedFaces, NextFRemeshSolved,
                      NextERemeshSolved);

  Geo::ComputeNormals(SolvedVertPos, SolvedFaces, FaceNormalsSolved,
                      VertNormalsSolved);

  // std::vector<Geo::Point3<ScalarType>> SolvedFacesColor;

  // REFINED MESH
  // std::vector<Geo::Point3<ScalarType>> RefinedFacesColor;
  // std::vector<Geo::Point3<ScalarType>> RemeshedFacesColor;

  Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
                      DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
                      VertNormalsRefinedTarget);
  Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
                      DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
                      VertNormalsRefinedSolved);

  Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
                      NextERefinedSolved);

  UpdateColor();
  Geo::ClusterOperations<ScalarType>::GetBorderCluster(
      ClusterFaces, Connectivity, PatchBoundaries);

  showInitialMeshing = false;
  showRemeshedDevelopable = true;
  showDevelopableConstraints = true;
  showMesh = false;
  showCross = false;
  showSing = false;
  DrawCorners = false;
  DrawMode = 1;

  ScalarType BorderL = BorderLenght(DevCond.DData.RefinedSolvedPos3D,
                                    DevCond.DData.RefinedFaces);
  std::cout << "*** BORDER LENGHT " << BorderL << " ***" << std::endl;
  PrintHausdrorff();
}


void BatchProcess() {
  ReinitializeData();
  // the ruling sampler of the optimization, before the conditions are first
  // updated (InitPatches): the previous run left the final one
  // (ReupdateDevelopFromScratch sets RulingModeFinal)
  if (RulingModeOpt == 0)
    DevCond.SType = STStochastic;
  else
    DevCond.SType = STBBorderDist;
  // bending experiments (command line)
  if (OptBendCLI >= 0)
    DevCond.opt_smooth_BendingWeight = OptBendCLI;
  if (OptAdaptCLI >= 0) {
    DevCond.opt_AdaptiveBend = (OptAdaptCLI > 0);
    DevCond.opt_AdaptiveBendInverse = (OptAdaptCLI == 2);
  }
  if (FinAdaptCLI >= 0) {
    DevCond.final_AdaptiveBend = (FinAdaptCLI > 0);
    DevCond.final_AdaptiveBendInverse = (FinAdaptCLI == 2);
  }
  std::cout << "BENDCFG opt " << DevCond.opt_smooth_BendingWeight << " "
            << DevCond.opt_AdaptiveBend << DevCond.opt_AdaptiveBendInverse
            << " final " << DevCond.final_smooth_BendingWeight << " "
            << DevCond.final_AdaptiveBend << DevCond.final_AdaptiveBendInverse
            << std::endl;
  // Record the start time
  auto start_time = std::chrono::high_resolution_clock::now();

  if (Symmetrize) {
    std::cout << "-1 - Symmetrize" << std::endl;
    SplitMeshPlane();
  }
  if ((!has_cross_field) || (Symmetrize)) {
    std::cout << "0 - Init Field By Curvatyre" << std::endl;
    InitFieldByCurvature();
    std::cout << "1 - Smoothing Field" << std::endl;
    SmoothGlobal();
  }
  RefineStep();
  std::cout << "2 - Init Graph" << std::endl;
  InitGraph();
  std::cout << "3 - Init Tracing" << std::endl;
  InitTracing();
  std::cout << "3 - Init Patches" << std::endl;
  InitPatches();
  std::cout << "4 - Decomposing" << std::endl;
  // PDeco.Decompose(Do_remove);

  DevCond.Init(MeshBox.Diag() * MaxDevErr,
               MeshBox.Diag() * opt_ruling_constant);

  if (RulingModeOpt == 0)
    DevCond.SType = STStochastic;
  else
    DevCond.SType = STBBorderDist;
  
  PDeco.dynamic_smooth=true;
  PDeco.progress_every = ProgressEvery;
  PDeco.relax_paths = RelaxPaths;
  PDeco.dynamics_smooth_steps = DynSmoothSteps;
  // PDeco.local_update_rings = LocalUpdateRings;
  // PDeco.early_reject_conditions = EarlyRejectConditions;
  // the region of the global update is decided by the condition
  DevCond.GlobalRings = LocalUpdateRings;
  // PDeco.BatchDecompose(Do_remove,PDeco.split_removal);
  // new library: BatchDecompose reads the split_removal member directly
  PDeco.BatchDecompose(Do_remove);
  // PDeco.AddAllPaths();
  std::cout << "Decomposition: " << PathSampl.SelectedPaths.size()
            << " paths, " << PatchM.NumPatches() << " patches" << std::endl;

  // if (Do_remove) {
  //   DevCond.Init(MeshBox.Diag() * MaxDevErr,
  //                MeshBox.Diag() * opt_ruling_constant);
  //   PDeco.RemovePaths();
  // }

  // if (PDeco.split_removal) {
  //   DevCond.Init(MeshBox.Diag() * MaxDevErr,
  //                MeshBox.Diag() * opt_ruling_constant);
  //   PDeco.RemoveSplitted();
  // }

  // if (!PDeco.dynamic_smooth) {
  //   std::cout << "5 - Smoothing" << std::endl;
  //   SmoothPaths();
  // }
  // always a final smoothing of the mesh with the paths as features, after
  // the dynamic one during the decomposition (Final Smooth Steps, 0 = off)
  if (smooth_steps > 0) {
    std::cout << "5 - Smoothing" << std::endl;
    SmoothPaths();
  }
  std::cout << "6 - Updating Shape" << std::endl;
  if (Symmetrize) {
    std::cout << "6.5 - Reassembling Symmetry" << std::endl;
    ReassembleMesh();
  }
  
  if (Symmetrize) {

    std::cout << "REMOVE SYMMETRY LINE" << std::endl;
    RemoveSymmetryLineIfPossible();
  }

  UpdateColorsAfterPathChange();
  
  // WriteOBJ("testDeh0.obj",VertPos, Connectivity);
  // exit(0);
  
  ReupdateDevelopFromScratch(true);
  //WriteOBJ("testDeh0.obj",SolvedVertPos,SolvedFaces);
  //exit(0);
  std::cout << "REUPDATING FROM SCRATCH" << std::endl;
   
  std::cout << "ITERATIVE UPDATE" << std::endl;
  // OriginalVertPos = VertPos;
  IterativeReupdateDevelopFromScratch(IteOpt, IteFixAllBorder, IteFixAllCorner,
                                      IteFixBorderCorner);

  std::cout << "REMESH WITH RULING" << std::endl;

  RemeshWithRuling();
  
  std::cout << "7 - Parametrizing" << std::endl;
  ParametrizeSolved();

  //    if (EtractSVG)
  //    {
  std::cout << "8 - Updating Colors" << std::endl;
  UpdateColorsAfterPathChange();
  //    }

  showInitialMeshing = false;
  showRefined = false;
  showRemeshedDevelopable = true;
  showDevelopableConstraints = true;
  showSing = false;
  showCross = false;
  DrawMode = 2;
  ViewMode = 1; // ruled surface
  //    showDevelopable=true;
  //    showInitialMeshingConstraints=true;
  //    showSing=false;
  //    showCross=false;

  // Perform some operation or instructions

  // Record the end time
  auto end_time = std::chrono::high_resolution_clock::now();

  // Calculate the elapsed time in milliseconds
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
      end_time - start_time);
  elapsed_time = duration.count() / 1000.0; // Convert to milliseconds

  std::cout << "Elapsed time: " << elapsed_time << " milliseconds" << std::endl;

  has_graph = true;
  has_init_patches = true;
  UpdateColor();

  ScalarType BorderL = BorderLenght(DevCond.DData.RefinedSolvedPos3D,
                                    DevCond.DData.RefinedFaces);
  std::cout << "*** BORDER LENGHT " << BorderL << " ***" << std::endl;

  PrintHausdrorff();

  showInitialMeshing = false;
  showRemeshedDevelopable = true;
  showDevelopableConstraints = true;
  showMesh = false;
  showCross = false;
  showSing = false;
  DrawCorners = false;
  DrawMode = 1;

  UpdateClusterFacesFromPatchM();
  Geo::ClusterOperations<ScalarType>::GetBorderCluster(
      ClusterFaces, Connectivity, PatchBoundaries);
  // PatchBoundaries
}

// void RefineStep()
// {
//     Geo::TracingPreprocess<ScalarType>::RefineCloseSingFaces(VertPos,
//     Connectivity, FaceCurv, SingIndex, 1); ComputeNormals(VertPos,
//     Connectivity, FaceNormals, VertNormals);
//     Geo::getFFAdjacency(Connectivity, NextF, NextE);

//     InitCrossFieldQualityAsAnisotropy<ScalarType>(FaceCurv);

//     SetVertCrossFromFace(VertPos, Connectivity, VertNormals, FaceCurv,
//     VertCurv); InitCrossFieldQualityAsAnisotropy<ScalarType>(VertCurv);

//     Field::CrossF<ScalarType>::getMinMaxQ(FaceCurv, minQCrossVert,
//     maxQCrossVert); GetFaceSingularities(FaceCurv, VertPos, Connectivity,
//     NextF, NextE, SingIndex, SingValue); PatchM.SetSingularities(SingIndex,
//     SingValue);

//     DevCond.Reallocate();
//     UpdateColorsAfterPathChange();
// }

void SetDecomposeBar() {
  ImGui::Begin(
      "Decompose", NULL,
      ImGuiWindowFlags_AlwaysAutoResize); // Create a window called "Hello,
                                          // world!" and append into it.

  //    ImGuiStyle& style = ImGui::GetStyle();
  //    ImVec4 defaultButtonColor = style.Colors[ImGuiCol_Button];
  //    style.Colors[ImGuiCol_Button] = ImVec4(1, 0, 1, 1.0f);
  //    style.Colors[ImGuiCol_ButtonHovered] =  ImVec4(1, 0, 1, 1.0f);
  //    style.Colors[ImGuiCol_ButtonActive] =  ImVec4(1, 0, 1, 1.0f);

#ifdef DEMO_MODE
  DevCond.opt_smooth_BorderSmooth = 6;
  DevCond.opt_smooth_BendingWeight = 2;
  IteOpt = 8;
  ImGui::SetNextItemWidth(100);
  float MaxDevErrf = (float)MaxDevErr;
  ImGui::InputFloat("Error", &MaxDevErrf);
  MaxDevErr = (ScalarType)MaxDevErrf;

  if (ImGui::Button("INIT")) {
    std::cout << "0 - Init Field By Curvatyre" << std::endl;
    InitFieldByCurvature();
    std::cout << "1 - Smoothing Field" << std::endl;
    SmoothGlobal();
    RefineStep();
    InitGraph();
    has_graph = true;
    showCross = false;
    std::cout << "3 - Init Tracing" << std::endl;
    InitTracing();
    std::cout << "3 - Init Patches" << std::endl;
    InitPatches();
    has_init_patches = true;
    std::cout << "4 - Decomposing" << std::endl;
    // PDeco.Decompose(Do_remove);

    DevCond.Init(MeshBox.Diag() * MaxDevErr,
                 MeshBox.Diag() * opt_ruling_constant);
    showCross = true;
    showSing = false;
  }
  if (ImGui::Button("SHOW MORPH")) {
    showCross = false;
    showSing = false;
    showMesh = false;
    DrawSelectedPaths = false;
    showRefined = true;
    showDevelopableConstraints = true;
  }
  if (ImGui::Button("ADD NEXT")) {
    showCross = false;
    showSing = false;
    bool terminated = false;
    bool solved = false;
    // PDeco.AddNext(solved, terminated);
    // new library: AddNextCandidate returns whether a path has been added
    bool added = false;
    PDeco.AddNextCandidate(solved, added);
    terminated = !added;

    UpdateColorsAfterPathChange();

    Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
                        NextERefinedSolved);
    Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
                        DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
                        VertNormalsRefinedSolved);

    Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
                        DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
                        VertNormalsRefinedTarget);
  }
  if (ImGui::Button("REMOVE NEXT")) {
    PDeco.RemoveNextIfPossible();

    UpdateColorsAfterPathChange();

    Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
                        NextERefinedSolved);
    Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
                        DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
                        VertNormalsRefinedSolved);

    Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
                        DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
                        VertNormalsRefinedTarget);
  }
  if (ImGui::Button("FINALIZE")) {
    ReupdateDevelopFromScratch(true);

    std::cout << "ITERATIVE UPDATE" << std::endl;
    OriginalVertPos = VertPos;
    IterativeReupdateDevelopFromScratch(IteOpt, IteFixAllBorder,
                                        IteFixAllCorner, IteFixBorderCorner);

    std::cout << "REMESH WITH RULING" << std::endl;

    RemeshWithRuling();

    std::cout << "7 - Parametrizing" << std::endl;
    ParametrizeSolved();

    //    if (EtractSVG)
    //    {
    std::cout << "8 - Updating Colors" << std::endl;
    UpdateColorsAfterPathChange();
    DrawMode = 1;
  }
  ImGui::End();
  return;
#else
  // OLD interface (one window), replaced by SetConditionsBar + SetToolsBar
//   //    if (ImGui::Button("remove Symm"))
//   //    {
//   //        RemoveSymmetryLineIfPossible();
//   //    }

//   // Display radio buttons with labels for each option
//   ImGui::Text("Decomposition Methpd:");
//   ImGui::RadioButton("Ruling Patch", &DecoposeMethod, 0); // Selects "Option 1"
//   ImGui::SameLine();
//   ImGui::RadioButton("Voronoi", &DecoposeMethod, 1); // Selects "Option 2"
//   ImGui::SameLine();
//   ImGui::RadioButton("VSA", &DecoposeMethod, 2); // Selects "Option 3"
//   ImGui::SameLine();
//   ImGui::RadioButton("ARAP", &DecoposeMethod, 3); // Selects "Option 3"

//   // // Display the selected option
//   // ImGui::Text("Selected option: %d", selected_option);

//   switch (DecoposeMethod) {
//   case 0: {
//     single_sing_cond = false;
//     match_sing_cond = false;
//     arap_cond = false;
//     developability_cond = true;
//     if (ImGui::Button("BATCH RULING")) {
//       BatchProcess();
//     }
//     break;
//   }
//   case 1:
//   case 2: {
//     if (ImGui::Button("BATCH CLUSTER")) {
//       BatchProcessCluster();
//     }
//     ImGui::SliderInt("Num Cluster", &TargetCl, -1, 100);
//     ImGui::SliderInt("Error %", &EnergyPerc, -1, 100);
//     ImGui::SliderFloat("Border L", &BorderL, -1, MeshBox.Diag() * 30);

//     if (ClusterFaces.size() > 0)
//     if (ImGui::Button("Save Decomposition")) {
//         SaveClusterData();
//     }
//     ImGui::End();
//     return;
//     break;
//   }

//   case 3: {
//     single_sing_cond = false;
//     match_sing_cond = false;
//     arap_cond = true;
//     developability_cond = false;
//     if (ImGui::Button("BATCH ARAP")) {
//       BatchProcess();
//     }
//     ImGui::End();
//     return;
//     break;
//   }
//   default:
//     assert(0);
//   }

//   // if (DecoposeMethod == 0) {
//   //   if (ImGui::Button("BATCH PROCESS")) {
//   //     BatchProcess();
//   //   }
//   // } else {
//   //   if (ImGui::Button("BATCH PROCESS")) {
//   //     BatchProcessCluster();
//   //     // if (DecoposeMethod==0)
//   //   }

//   //   // int myInt = 0;
//   //   ImGui::SliderInt("Num Cluster", &TargetCl, -1, 100);
//   //   // ScalarType CurrL=
//   //   ImGui::SliderInt("Error %", &EnergyPerc, -1, 100);
//   //   ImGui::SliderFloat("Border L", &BorderL, -1, MeshBox.Diag() * 30);

//   //   if (ClusterFaces.size() > 0)
//   //     if (ImGui::Button("Save Decomposition")) {
//   //       SaveClusterData();
//   //       // BatchProcessCluster();
//   //       // if (DecoposeMethod==0)
//   //     }
//   //   ImGui::End();
//   //   return;
//   // }

//   ImGui::SameLine();
//   ImGui::Checkbox("Symmetry", &Symmetrize);
//   ImGui::SameLine();
//   ImGui::Checkbox("SVG", &EtractSVG);
//   ImGui::SameLine();
//   ImGui::Checkbox("Final Remove", &Do_remove);

//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "PREPROCESS");
//   if (has_cross_field) {
//     if (ImGui::Button("Refine Where needed")) {
//       RefineStep();
//     }
//   }
//   if (ImGui::Button("Split Symmetry")) {
//     SplitMeshPlane();
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Reassemble Symmetry")) {
//     ReassembleMesh();
//   }
//   //    if (ImGui::Button("Screenshot de"))
//   //    {
//   //        SaveScreenShots();
//   //    }
//   //    style.Colors[ImGuiCol_Button] = defaultButtonColor;
//   //    style.Colors[ImGuiCol_ButtonHovered] =  defaultButtonColor;
//   //    style.Colors[ImGuiCol_ButtonActive] =  defaultButtonColor;

//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "GRAPH");

//   ImGui::SliderFloat("Drift", &drift_penalty, 0, 1000);
//   ImGui::SliderFloat("Max Angle", &maxAngle, 0, 90);
//   ImGui::InputInt("Diffuse Step", &diffuse_step);

//   //    if (ImGui::Button("Init Patches"))
//   //    {
//   //        InitPatches();
//   //    }

//   ImGui::Separator();
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "DECOMPOSITION");

//   ImGui::SetNextItemWidth(100);
//   ImGui::InputInt("Samples", &PathSampl.NumSamples);

//   // ImGui::TextColored(ImVec4(0, 0, 1, 1), "structure");
//   // ImGui::Checkbox("Darts", &PDeco.allow_darts);
//   // ImGui::SameLine();
//   // ImGui::Checkbox("Concave", &PDeco.allow_concave);

//   //    ImGui::TextColored(ImVec4(0, 0, 1, 1), "topology");
//   //    ImGui::Checkbox("1 Boundary", &single_boundary_cond);
//   //    ImGui::SameLine();
//   //    ImGui::Checkbox("Disk Like", &disk_like_cond);

//   // ImGui::TextColored(ImVec4(0, 0, 1, 1), "singularity");
//   // ImGui::Checkbox("1 Sing Patch", &single_sing_cond);
//   // ImGui::SameLine();
//   // ImGui::Checkbox("Sing Match", &match_sing_cond);

//   ImGui::TextColored(ImVec4(0, 0, 1, 1), "sides");
//   // ImGui::SetNextItemWidth(50);
//   // ImGui::InputInt("Min Sides",&MinSides,0);
//   // ImGui::SameLine();
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputInt("Max Sides", &MaxSides, 0);

//   ImGui::TextColored(ImVec4(0, 0, 1, 1), "developability");
//   ImGui::Checkbox("Developability", &developability_cond);
//   ImGui::Checkbox("Gauss Curv", &gauss_cond);
//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(100);
//   ImGui::InputFloat("Max Gauss (deg)", &MaxGaussCurv);
//   ImGui::SetNextItemWidth(100);
//   if (ImGui::InputInt("Local Solve Rings (-1 global)", &LocalUpdateRings))
//     LocalUpdateRings = std::max(-1, LocalUpdateRings);
//   // PDeco.local_update_rings = LocalUpdateRings;
//   // ImGui::Checkbox("Early Reject", &EarlyRejectConditions);
//   // PDeco.early_reject_conditions = EarlyRejectConditions;
//   DevCond.GlobalRings = LocalUpdateRings;
//   ImGui::Checkbox("Relax Paths", &RelaxPaths);
//   PDeco.relax_paths = RelaxPaths;
//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(80);
//   if (ImGui::InputInt("Dyn Smooth Steps", &DynSmoothSteps))
//     DynSmoothSteps = std::max(0, DynSmoothSteps);
//   PDeco.dynamics_smooth_steps = DynSmoothSteps;
//   float MaxDevErrf = (float)MaxDevErr;
//   // ImGui::SameLine();
//   ImGui::SetNextItemWidth(100);
//   ImGui::InputFloat("Max Dev Error", &MaxDevErrf);
//   MaxDevErr = (ScalarType)MaxDevErrf;

//   float optRule = opt_ruling_constant;
//   ImGui::SetNextItemWidth(100);
//   ImGui::InputFloat("Optimize Ruling Dens", &optRule);
//   optRule = std::max(optRule, (float)DEV_INTERVAL / 2);
//   optRule = std::min(optRule, 0.1f);
//   opt_ruling_constant = (ScalarType)optRule;
//   DevCond.Init(MeshBox.Diag() * MaxDevErr,
//                MeshBox.Diag() * opt_ruling_constant);

//   float smoothBordOpt = DevCond.opt_smooth_BorderSmooth;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("Opt Smooth Bord", &smoothBordOpt);
//   DevCond.opt_smooth_BorderSmooth = (ScalarType)smoothBordOpt;
//   ImGui::SameLine();

//   float smoothBendOpt = DevCond.opt_smooth_BendingWeight;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("Opt Smooth Bend", &smoothBendOpt);
//   DevCond.opt_smooth_BendingWeight = (ScalarType)smoothBendOpt;
//   ImGui::SameLine();
//   ImGui::Checkbox("Opt Adaptive Bend", &DevCond.final_AdaptiveBend);

//   float anchorWOpt = DevCond.opt_smoot_AnchorPointsWeight;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("Opt Anchor Weight", &anchorWOpt);
//   DevCond.opt_smoot_AnchorPointsWeight = (ScalarType)anchorWOpt;

//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(50);
//   ImGui::Checkbox("Opt Bilaplacian", &DevCond.opt_bilaplacian);

//   static const char *ruleModeOpt[] = {"Stochastic", "Border"};

//   ImGui::SetNextItemWidth(100);
//   ImGui::Combo("Rule Mode Optimization", &RulingModeOpt, ruleModeOpt,
//                IM_ARRAYSIZE(ruleModeOpt));

//   //    ImGui::InputFloat("Max Dev Error", &MaxDevErrf);
//   //    MaxDevErr=(ScalarType)MaxDevErrf;

//   //    float ruling_spacef=(float)ruling_space;
//   //    //ImGui::SameLine();
//   //    ImGui::SetNextItemWidth(100);
//   //    ImGui::InputFloat("Ruling Space", &ruling_spacef);
//   //    ruling_space=(ScalarType)ruling_spacef;

//   //    float ruling_space_remf=(float)ruling_remove;
//   //    //ImGui::SameLine();
//   //    ImGui::SetNextItemWidth(100);
//   //    ImGui::InputFloat("Ruling Space Remove", &ruling_space_remf);
//   //    ruling_remove=(ScalarType)ruling_space_remf;

//   //    float ruling_remove_splitf=(float)ruling_remove_split;
//   //    //ImGui::SameLine();
//   //    ImGui::SetNextItemWidth(100);
//   //    ImGui::InputFloat("Ruling Space Split", &ruling_remove_splitf);
//   //    ruling_remove_split=(ScalarType)ruling_remove_splitf;

//   ImGui::Checkbox("Final Split", &PDeco.split_removal);

//   bool needUpdate = UpdateConditions();
//   if (needUpdate)
//     InitConditions();

//   ImGui::Separator();
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "FINAL OPTIMIZATION");

//   float smoothBord = DevCond.final_smooth_BorderSmooth;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("F Smooth Bord", &smoothBord);
//   DevCond.final_smooth_BorderSmooth = (ScalarType)smoothBord;
//   ImGui::SameLine();

//   float smoothBend = DevCond.final_smooth_BendingWeight;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("F Smooth Bend", &smoothBend);
//   DevCond.final_smooth_BendingWeight = (ScalarType)smoothBend;
//   ImGui::SameLine();
//   ImGui::Checkbox("F Adaptive Bend", &DevCond.final_AdaptiveBend);

//   float anchorW = DevCond.final_smoot_AnchorPointsWeight;
//   ImGui::SetNextItemWidth(50);
//   ImGui::InputFloat("F Anchor Weight", &anchorW);
//   DevCond.final_smoot_AnchorPointsWeight = (ScalarType)anchorW;

//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(50);
//   ImGui::Checkbox("F Bilaplacian", &DevCond.final_bilaplacian);
//   ImGui::SameLine();
//   ImGui::Checkbox("F Reproject", &DevCond.final_reproject);

//   // ImGui::Checkbox("Dynamic Smooth", &PDeco.dynamic_smooth);
//   // ImGui::SameLine();

//   float finalRule = final_ruling_constant;
//   ImGui::InputFloat("Final Ruling Dens Ratio", &finalRule);
//   finalRule = std::max(finalRule, 0.2f);
//   finalRule = std::min(finalRule, 1.f);
//   final_ruling_constant = (ScalarType)finalRule;

//   static const char *ruleModeFinal[] = {"Stochastic", "Border"};
//   ImGui::SetNextItemWidth(100);
//   ImGui::Combo("Rule Mode Final", &RulingModeFinal, ruleModeFinal,
//                IM_ARRAYSIZE(ruleModeFinal));

//   ImGui::SetNextItemWidth(100);
//   ImGui::InputInt("Smooth Steps", &smooth_steps);
//   ImGui::SameLine();
//   if (ImGui::Button("Smooth"))
//     SmoothPaths();

//   if (PatchM.NumPatches() != 0) {

//     if (ImGui::Button("Update Develop")) {
//       ReupdateDevelopFromScratch();
//       RemeshWithRuling();
//     }
//   }
//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "ITERATIVE OPTIMIZATION");

//   ImGui::SetNextItemWidth(80);
//   ImGui::InputInt("Iteration", &IteOpt);
//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(80);
//   ImGui::Checkbox("Fix All B", &IteFixAllBorder);
//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(80);
//   ImGui::Checkbox("Fix All C", &IteFixAllCorner);
//   ImGui::SameLine();
//   ImGui::SetNextItemWidth(80);
//   ImGui::Checkbox("Fix All BC", &IteFixBorderCorner);

//   // if (PatchM.NumPatches() == 0)
//   // {
//   //     ImGui::End();
//   //     return;
//   // }

//   if (ImGui::Button("Update Develop Iterative")) {
//     IterativeReupdateDevelopFromScratch(IteOpt, IteFixAllBorder,
//                                         IteFixAllCorner, IteFixBorderCorner);
//     RemeshWithRuling();
//     ParametrizeSolved();
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Remesh")) {
//     RemeshWithRuling();
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Parametrise")) {
//     ParametrizeSolved();
//   }
//   // ImGui::Checkbox("Final Remove", &Do_remove);

//   ImGui::Separator();

//   ImGui::TextColored(ImVec4(1, 0, 1, 1), "PROCESS PIPELINE");

//   if (!has_cross_field) {
//     ImGui::End();
//     return;
//   }

//   if (ImGui::Button("Init Graph")) {
//     InitGraph();
//     has_graph = true;
//     showCross = false;
//   }

//   if (!has_graph) {
//     ImGui::End();
//     return;
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Init Tracing")) {
//     InitTracing();
//     InitPatches();
//     has_init_patches = true;
//   }
//   if (!has_init_patches) {
//     ImGui::End();
//     return;
//   }

//   if (ImGui::Button("Add Next")) {
//     bool terminated = false;
//     bool solved = false;
//     // PDeco.AddNext(solved, terminated);
//     // new library: AddNextCandidate returns whether a path has been added
//     bool added = false;
//     PDeco.AddNextCandidate(solved, added);
//     terminated = !added;

//     UpdateColorsAfterPathChange();

//     Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
//                         NextERefinedSolved);
//     Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
//                         DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
//                         VertNormalsRefinedSolved);

//     Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
//                         DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
//                         VertNormalsRefinedTarget);
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Remove")) {
//     PDeco.RemoveNextIfPossible();

//     UpdateColorsAfterPathChange();

//     Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
//                         NextERefinedSolved);
//     Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
//                         DevCond.DData.RefinedFaces, FaceNormalsRefinedSolved,
//                         VertNormalsRefinedSolved);

//     Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
//                         DevCond.DData.RefinedFaces, FaceNormalsRefinedTarget,
//                         VertNormalsRefinedTarget);
//   }
//   ImGui::SameLine();
//   if (ImGui::Button("Resample")) {
//     // PDeco.RetraceOnUnsolved();
//     // new library: set the sampling space on unsolved patches and retrace
//     PDeco.InitSampling(true);
//     PDeco.RetraceCandidates();
//   }

//   if (ImGui::Button("Decompose")) {
//     PDeco.Decompose(Do_remove);
//     UpdateColorsAfterPathChange();
//   }

//   // ImGui::SetNextItemWidth(100);
//   // ImGui::InputInt("Smooth Steps", &smooth_steps);
//   // ImGui::SameLine();
//   // if (ImGui::Button("Smooth"))
//   //     SmoothPaths();

//   // if (ImGui::Button("Update Develop"))
//   // {
//   //     ReupdateDevelopFromScratch();
//   //     RemeshWithRuling();
//   // }
//   // ImGui::SameLine();
//   // if (ImGui::Button("Remesh"))
//   // {
//   //     RemeshWithRuling();
//   // }
//   // ImGui::SameLine();
//   // if (ImGui::Button("Parametrise"))
//   // {
//   //     ParametrizeSolved();
//   // }
  ImGui::End();
#endif
}

// void SaveSubMeshes()
// {
//     //std::string subMeshFilename=ProjectName;
//     std::string subMeshFilename=folderProjectName+"/"+MeshName;
//     subMeshFilename.append("_submesh.obj");
//     PDeco.SaveSubMeshes(subMeshFilename);
// }

std::string TextureFilename;

bool SaveTxt() {
  TextureFilename = folderProjectName + "/" + MeshName;
  TextureFilename.append("_text.bmp");
  TxtExporter<ScalarType>::SaveTxt(UVSolvedRemeshedMesh, RemeshedSolvedFaces,
                                   TextureFilename.c_str());
  return 0;
}

void SaveDevelopable() {
  // std::string devMeshFilename=ProjectName;
  std::string devMeshFilename = folderProjectName + "/" + MeshName;
  devMeshFilename.append("_deformed.obj");
  WriteOBJ(devMeshFilename.c_str(), SolvedVertPos, SolvedFaces);

  std::string devMeshFilenameRefined = folderProjectName + "/" + MeshName;
  devMeshFilenameRefined.append("_deformed_ref.obj");
  WriteOBJ(devMeshFilenameRefined.c_str(), DevCond.DData.RefinedSolvedPos3D,
           DevCond.DData.RefinedFaces);

  std::string remMeshFilenameRefined = folderProjectName + "/" + MeshName;
  remMeshFilenameRefined.append("_developable.obj");

  std::vector<Geo::Point2<ScalarType>> NormalizedUV = UVSolvedRemeshedMesh;
  TxtExporter<ScalarType>::NormalizeUV(NormalizedUV);

  // WriteOBJ(remMeshFilenameRefined.c_str(),RemeshedSolvedVertPos,UVSolvedRemeshedMesh,
  //          RemeshedSolvedFaces);
  WriteOBJ(remMeshFilenameRefined, RemeshedSolvedVertPos, NormalizedUV,
           RemeshedSolvedFaces, TextureFilename);

  //    WriteOBJ(std::string meshFile,
  //   const std::vector<Geo::Point3<ScalarType> > &VertPos,
  //   const std::vector<Geo::Point2<ScalarType> > &UVPos,
  //   const std::vector<std::vector<int> > &Connectivity,
  //   char *pathTxt=NULL)
}

void SavePatches() {
  // std::string PatchFilename=ProjectName;
  std::string PatchFilename = folderProjectName + "/" + MeshName;
  PatchFilename.append("_layout.patch");
  PDeco.SavePatchesLayout(PatchFilename);
}

// void SaveSVG()
//{

//    std::string subMeshFilename=folderProjectName+"/"+MeshName;
//    subMeshFilename.append("_layout.svg");
//    SvgExporter<ScalarType>::SVGParameters Param;
//    Param.out_file=subMeshFilename;
//    Param.scaleVal=2.3560;
//    Param.border_size*=Param.scaleVal;
//    Param.border_sheet*=Param.scaleVal;
//    Param.text_size*=Param.scaleVal;
//    //    Param.text_dist*=Param.scaleVal;
//    //    Param.strokeCut*=Param.scaleVal;
//    //    Param.strokeIntern*=Param.scaleVal;

//    std::vector<std::vector<ScalarType> > VertPos3D,VertPos2D;
//    VertPos3D.resize(SolvedVertPos.size());
//    VertPos2D.resize(SolvedVertPos.size());
//    for (size_t i=0;i<SolvedVertPos.size();i++)
//    {
//        VertPos3D[i].push_back(SolvedVertPos[i].X);
//        VertPos3D[i].push_back(SolvedVertPos[i].Y);
//        VertPos3D[i].push_back(SolvedVertPos[i].Z);

//        VertPos2D[i].push_back(UVSolvedMesh[i].X);
//        VertPos2D[i].push_back(UVSolvedMesh[i].Y);
//        //VertPos2D[i].push_back(SolvedVertPos[i].Z);
//    }

//    //std::vector<Geo::Point3<ScalarType> > MergedPos3D=VertPos3D;
//    SvgExporter<ScalarType>::ExportPolyline(VertPos3D,VertPos2D,SolvedFaces,SolvedFaces,Param);
//}

void SaveSVG() {

  std::string subMeshFilename = folderProjectName + "/" + MeshName;
  subMeshFilename.append("_layout.svg");
  std::cout << "SAVING:" << subMeshFilename.c_str() << std::endl;
  SVGParam.out_file = subMeshFilename;

  // Param.scaleVal=2.3560;
  //  Param.border_size*=Param.scaleVal;
  //  Param.border_sheet*=Param.scaleVal;
  //  Param.text_size*=Param.scaleVal;
  //     Param.text_dist*=Param.scaleVal;
  //     Param.strokeCut*=Param.scaleVal;
  //     Param.strokeIntern*=Param.scaleVal;

  std::vector<std::vector<ScalarType>> VertPos3D, VertPos2D;
  VertPos3D.resize(RemeshedSolvedVertPos.size());
  VertPos2D.resize(RemeshedSolvedVertPos.size());
  for (size_t i = 0; i < RemeshedSolvedVertPos.size(); i++) {
    VertPos3D[i].push_back(RemeshedSolvedVertPos[i].X);
    VertPos3D[i].push_back(RemeshedSolvedVertPos[i].Y);
    VertPos3D[i].push_back(RemeshedSolvedVertPos[i].Z);

    VertPos2D[i].push_back(UVSolvedRemeshedMesh[i].X);
    VertPos2D[i].push_back(UVSolvedRemeshedMesh[i].Y);
    // VertPos2D[i].push_back(SolvedVertPos[i].Z);
  }

  // std::vector<Geo::Point3<ScalarType> > MergedPos3D=VertPos3D;
  std::vector<std::pair<int, int>> RulingExtremes;
  DevelopableStatistics<ScalarType>::GetRulingExtremes(
      DevCond.DData.SolvedDevelopabilityEdges, RulingExtremes);

  // save the pos
  std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>>
      RulingExtremesPos;
  for (size_t i = 0; i < RulingExtremes.size(); i++) {
    int IndexV0 = RulingExtremes[i].first;
    int IndexV1 = RulingExtremes[i].second;
    Geo::Point3<ScalarType> P0 = DevCond.DData.RefinedSolvedPos3D[IndexV0];
    Geo::Point3<ScalarType> P1 = DevCond.DData.RefinedSolvedPos3D[IndexV1];
    std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> Key(
        std::min(P0, P1), std::max(P0, P1));
    RulingExtremesPos.insert(Key);
  }
  // retrieve index on remeshed
  RulingExtremes.clear();
  for (size_t i = 0; i < RemeshedSolvedFaces.size(); i++)
    for (size_t j = 0; j < RemeshedSolvedFaces[i].size(); j++) {
      int IndexV0 = RemeshedSolvedFaces[i][j];
      int IndexV1 = RemeshedSolvedFaces[i][(j + 1) % 3];
      Geo::Point3<ScalarType> P0 = RemeshedSolvedVertPos[IndexV0];
      Geo::Point3<ScalarType> P1 = RemeshedSolvedVertPos[IndexV1];
      std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> Key(
          std::min(P0, P1), std::max(P0, P1));
      if (RulingExtremesPos.count(Key) == 0)
        continue;
      std::pair<int, int> KeyE(std::min(IndexV0, IndexV1),
                               std::max(IndexV0, IndexV1));
      RulingExtremes.push_back(KeyE);
    }
  std::sort(RulingExtremes.begin(), RulingExtremes.end());
  RulingExtremes.erase(
      std::unique(RulingExtremes.begin(), RulingExtremes.end()),
      RulingExtremes.end());
  SvgExporter<ScalarType>::ExportPolyline(
      VertPos3D, VertPos2D, RemeshedSolvedFaces, RemeshedSolvedFaces,
      RulingExtremes, SVGParam);
}

#define cimg_display 0 // Disable CImg display
#include "./external/CImg.h"
using namespace cimg_library;

void SaveDevelopableBooleanParts() {
  std::vector<Geo::Point3<ScalarType>> ShellVert;
  std::vector<std::vector<int>> ShellFaces;
  std::vector<Geo::Point3<ScalarType>> RemPartVert;
  std::vector<std::vector<int>> RemPartFaces;
  DevelopableBooleanParts<ScalarType>::ExtractShell(
      SolvedVertPos, SolvedFaces, RemeshedSolvedVertPos, RemeshedSolvedFaces,
      ShellVert, ShellFaces, RemPartVert, RemPartFaces);

  std::string ShellMFilename = folderProjectName + "/" + MeshName;
  ShellMFilename.append("_shell.obj");
  WriteOBJ(ShellMFilename.c_str(), ShellVert, ShellFaces);

  std::string RemMFilename = folderProjectName + "/" + MeshName;
  RemMFilename.append("_rem.obj");
  WriteOBJ(RemMFilename.c_str(), RemPartVert, RemPartFaces);
}

// std::vector<std::vector<int>> SamePosV;
// void FindSamePosV()
// {
//   for (size_t i=0;i<)
// }

void SaveAll() {
  currScrShot = 0;
  // // SaveSubMeshes();
  // glfwSwapBuffers(window);
  // // Poll for and process events
  // glfwPollEvents();
  // SaveScreeshotsAndError(std::string("devel"));
  // CurrCol=6;
  // //DrawInitalPos=true;
  // showMesh=true;
  // showRemeshedDevelopable=false;
  // showDevelopableConstraints=false;
  // glfwSwapBuffers(window);
  // // Poll for and process events
  // glfwPollEvents();
  // SaveScreeshotsAndError(std::string("error"));

  SaveSetup();
  SavePatches();
  SaveTxt();
  SaveField();
  SaveMesh();
  SaveDevelopable();
  if (EtractSVG) {
    std::cout << "*****SAVING SVG******" << std::endl;
    SaveSVG();
  }
  SaveDevelopableBooleanParts();
}

void SetExportBar() {
  ImGui::Begin(
      "Export", NULL,
      ImGuiWindowFlags_AlwaysAutoResize); // Create a window called "Hello,
                                          // world!" and append into it.

  // if (ImGui::Button("Extract Dual"))
  //     Geo::DualPatch<ScalarType>::ExtractDual(VertPos,Connectivity,PatchM,SidesMidP);
  // PatchM.ExtractDual();

  ImGui::Separator();
  ImGui::TextColored(ImVec4(1, 0, 1, 1), "SAVE");

  if (ImGui::Button("Save All Data")) {
    UpdateCurrentDateTimeCompact();
    CreateOutputFolder();
    SaveSetup();
    SaveAll();
  }
  if (ImGui::Button("Save SVG")) {
    SaveSVG();
  }
  ImGui::End();
}

// condition names in yellow (as in FlowLoops)
static const ImVec4 GUIConditionColor(1, 1, 0, 1);
static const ImVec4 GUISectionColor(1, 0, 1, 1);

// window with all the conditions of the decomposition
void SetConditionsBar() {
  ImGui::Begin("Conditions", NULL, ImGuiWindowFlags_AlwaysAutoResize);

  // only the ruling patch decomposition (Voronoi, VSA and ARAP removed)
  DecoposeMethod = 0;
  single_sing_cond = false;
  match_sing_cond = false;
  arap_cond = false;
  developability_cond = true;

  ImGui::TextColored(GUIConditionColor, "SIDES");
  ImGui::SetNextItemWidth(50);
  ImGui::InputInt("Max Sides", &MaxSides, 0);

  ImGui::Separator();
  ImGui::TextColored(GUIConditionColor, "DEVELOPABILITY");
  // ImGui::Checkbox("Developability", &developability_cond);
  // (always on for the ruling patch decomposition, it was forced every frame)

  // local (changed patches + rings) or global update and check
  int SolveMode = LocalSolve ? 0 : 1;
  ImGui::RadioButton("Local", &SolveMode, 0);
  ImGui::SameLine();
  ImGui::RadioButton("Global", &SolveMode, 1);
  LocalSolve = (SolveMode == 0);
  if (LocalSolve) {
    ImGui::SameLine();
    ImGui::SetNextItemWidth(80);
    if (ImGui::InputInt("Rings", &LocalSolveRings))
      LocalSolveRings = std::max(0, LocalSolveRings);
  }
  LocalUpdateRings = LocalSolve ? LocalSolveRings : -1;
  DevCond.GlobalRings = LocalUpdateRings;

  float MaxDevErrf = (float)MaxDevErr;
  ImGui::SetNextItemWidth(100);
  ImGui::InputFloat("Max Dev Error", &MaxDevErrf);
  MaxDevErr = (ScalarType)MaxDevErrf;

  // advanced parameters of the developability condition (ruling sampling and
  // weights of the global solve used during the decomposition; the final
  // deformation has its own weights in the Tools window)
  if (ImGui::TreeNode("Advanced")) {
    float optRule = opt_ruling_constant;
    ImGui::SetNextItemWidth(100);
    // ImGui::InputFloat("Optimize Ruling Dens", &optRule);
    ImGui::InputFloat("Ruling Density", &optRule);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("spacing of the sampled rulings (fraction of the bbox diagonal)");
    optRule = std::max(optRule, (float)DEV_INTERVAL / 2);
    optRule = std::min(optRule, 0.1f);
    opt_ruling_constant = (ScalarType)optRule;

    static const char *ruleModeOpt[] = {"Stochastic", "Border"};
    ImGui::SetNextItemWidth(100);
    ImGui::Combo("Rule Mode Optimization", &RulingModeOpt, ruleModeOpt,
                 IM_ARRAYSIZE(ruleModeOpt));
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("ruling sampler used while decomposing (the final one is in Tools)");

    // ImGui::SetNextItemWidth(100);
    // if (ImGui::InputInt("Local Solve Rings (-1 global)", &LocalUpdateRings))
    //   LocalUpdateRings = std::max(-1, LocalUpdateRings);
    // DevCond.GlobalRings = LocalUpdateRings;
    // (now the Local / Global switch at the top of the condition)

    // smoothness of the patch borders
    ImGui::TextDisabled("Smooth Line");
    float smoothBordOpt = DevCond.opt_smooth_BorderSmooth;
    ImGui::SetNextItemWidth(50);
    // ImGui::InputFloat("Opt Smooth Bord", &smoothBordOpt);
    ImGui::InputFloat("Smooth Border", &smoothBordOpt);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("weight of the smoothness of the patch borders (0 = off)");
    DevCond.opt_smooth_BorderSmooth = (ScalarType)smoothBordOpt;
    ImGui::SameLine();
    ImGui::Checkbox("Bilaplacian", &DevCond.opt_bilaplacian);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("5-vertex bilaplacian along the border instead of edge length");

    // smoothness of the bending across the rulings
    ImGui::TextDisabled("Smooth Bending");
    float smoothBendOpt = DevCond.opt_smooth_BendingWeight;
    ImGui::SetNextItemWidth(50);
    // ImGui::InputFloat("Opt Smooth Bend", &smoothBendOpt);
    ImGui::InputFloat("Smooth Bend", &smoothBendOpt);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("weight of the bending smoothness across the rulings (0 = off)");
    DevCond.opt_smooth_BendingWeight = (ScalarType)smoothBendOpt;
    ImGui::SameLine();
    // ImGui::Checkbox("Opt Adaptive Bend", &DevCond.final_AdaptiveBend);
    // (it changed the final parameter instead of the optimization one)
    ImGui::Checkbox("Adaptive Bend", &DevCond.opt_AdaptiveBend);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Smooth Bend x (1 - AvgAnisotropy/0.4), one factor per patch");
    ImGui::SameLine();
    ImGui::Checkbox("Inverse", &DevCond.opt_AdaptiveBendInverse);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("inverted adaptive factor: Smooth Bend x min(AvgAnisotropy/0.4, 1)");

    // attraction to the target
    ImGui::TextDisabled("Anchor");
    float anchorWOpt = DevCond.opt_smoot_AnchorPointsWeight;
    ImGui::SetNextItemWidth(50);
    // ImGui::InputFloat("Opt Anchor Weight", &anchorWOpt);
    ImGui::InputFloat("Anchor Weight", &anchorWOpt);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("soft attraction of the patch side vertices to their target position (0 = off)");
    DevCond.opt_smoot_AnchorPointsWeight = (ScalarType)anchorWOpt;
    ImGui::TreePop();
  }
  DevCond.Init(MeshBox.Diag() * MaxDevErr,
               MeshBox.Diag() * opt_ruling_constant);

  ImGui::Separator();
  ImGui::TextColored(GUIConditionColor, "GAUSSIAN CURVATURE");
  ImGui::Checkbox("Use", &gauss_cond);
  ImGui::SameLine();
  ImGui::SetNextItemWidth(100);
  ImGui::InputFloat("Max Total Curvature (deg)", &MaxGaussCurv);

  bool needUpdate = UpdateConditions();
  if (needUpdate)
    InitConditions();

  ImGui::End();
}

// window with the tools: batch, decomposition options, final optimization,
// export and the step by step commands
void SetToolsBar() {
  ImGui::Begin("Tools", NULL, ImGuiWindowFlags_AlwaysAutoResize);

  if (ImGui::Button("BATCH RULING")) {
    BatchProcess();
  }
  ImGui::SameLine();
  ImGui::Checkbox("Symmetry", &Symmetrize);
  if (Symmetrize) {
    ImGui::SameLine();
    ImGui::Checkbox("Check Sym Line", &SymmetryCheckDev);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("remove the symmetry line only where the merged patches are developable");
    // ImGui::SameLine();
    // ImGui::Checkbox("Show Plane", &ShowSymmPlane);
    // (in the Render window)
  }
  // ImGui::SameLine();
  // ImGui::Checkbox("SVG", &EtractSVG);
  // (the SVG is exported with the Save SVG button, -svg in batch)

  ImGui::Separator();
  ImGui::TextColored(GUISectionColor, "DECOMPOSITION");
  ImGui::SetNextItemWidth(100);
  ImGui::InputInt("Samples", &PathSampl.NumSamples);
  ImGui::SetNextItemWidth(100);
  if (ImGui::InputInt("Dyn Smooth Steps", &DynSmoothSteps))
    DynSmoothSteps = std::max(0, DynSmoothSteps);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("smoothing steps around each added path (0 = off)");
  PDeco.dynamics_smooth_steps = DynSmoothSteps;
  ImGui::Checkbox("Relax Paths", &RelaxPaths);
  PDeco.relax_paths = RelaxPaths;
  ImGui::SameLine();
  ImGui::Checkbox("Split When Remove", &PDeco.split_removal);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("in the final removal try also to split the paths");
  // last step of the decomposition (always done in batch): smoothing of the
  // mesh with the paths as features; the button applies it again by hand
  ImGui::SetNextItemWidth(100);
  if (ImGui::InputInt("Final Smooth Steps", &smooth_steps))
    smooth_steps = std::max(0, smooth_steps);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("smoothing of the mesh at the end of the decomposition, paths as features (0 = off)");
  ImGui::SameLine();
  if (ImGui::Button("Smooth"))
    SmoothPaths();
  ImGui::SameLine();
  ImGui::Checkbox("Reproject##smooth", &SmoothReproject);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("keep the smoothed mesh on the surface before the smoothing");
  // final remove always done
  Do_remove = true;

  ImGui::Separator();
  ImGui::TextColored(GUISectionColor, "FINAL RULED SURFACE");
  ImGui::SetNextItemWidth(100);
  ImGui::InputInt("Optimization Steps", &IteOpt);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("max iterations of solve + smoothing of the final surface");
  float IteConvf = (float)IteConvergenceThr;
  ImGui::SetNextItemWidth(100);
  ImGui::InputFloat("Convergence", &IteConvf, 0, 0, "%.4f");
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("stop when the solution moves less than this (x bbox diagonal, 0 = all steps)");
  IteConvergenceThr = (ScalarType)IteConvf;
  if ((PatchM.NumPatches() != 0) && ImGui::Button("Update Ruling")) {
    IterativeReupdateDevelopFromScratch(IteOpt, IteFixAllBorder,
                                        IteFixAllCorner, IteFixBorderCorner);
    RemeshWithRuling();
    ParametrizeSolved();
  }

  // the two smoothing factors of the final surface, always visible
  {
    float smoothBord = DevCond.final_smooth_BorderSmooth;
    ImGui::SetNextItemWidth(60);
    ImGui::InputFloat("Line Smoothing", &smoothBord);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("smoothness of the patch borders");
    DevCond.final_smooth_BorderSmooth = (ScalarType)smoothBord;
    ImGui::SameLine();
    float smoothBend = DevCond.final_smooth_BendingWeight;
    ImGui::SetNextItemWidth(60);
    ImGui::InputFloat("Bend Smoothing", &smoothBend);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("smoothness of the bending across the rulings");
    DevCond.final_smooth_BendingWeight = (ScalarType)smoothBend;
  }

  if (ImGui::TreeNode("Advanced##final")) {
    ImGui::TextDisabled("Smooth Line");
    // float smoothBord = DevCond.final_smooth_BorderSmooth;
    // ImGui::SetNextItemWidth(50);
    // ImGui::InputFloat("Smooth Border", &smoothBord);
    // DevCond.final_smooth_BorderSmooth = (ScalarType)smoothBord;
    // ImGui::SameLine();
    // (Smooth Border out of Advanced)
    ImGui::Checkbox("Bilaplacian", &DevCond.final_bilaplacian);

    ImGui::TextDisabled("Smooth Bending");
    // float smoothBend = DevCond.final_smooth_BendingWeight;
    // ImGui::SetNextItemWidth(50);
    // ImGui::InputFloat("Smooth Bend", &smoothBend);
    // DevCond.final_smooth_BendingWeight = (ScalarType)smoothBend;
    // ImGui::SameLine();
    // (Smooth Bend out of Advanced)
    ImGui::Checkbox("Adaptive Bend", &DevCond.final_AdaptiveBend);
    ImGui::SameLine();
    ImGui::Checkbox("Inverse", &DevCond.final_AdaptiveBendInverse);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Smooth Bend x min(AvgAnisotropy/0.4, 1)");
    ImGui::SameLine();
    ImGui::Checkbox("Per Ruling",
                    &DevelopablePatch<ScalarType>::LocalAdaptiveBend());
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("anisotropy where each ruling passes (off: patch average)");

    ImGui::TextDisabled("Anchor");
    float anchorW = DevCond.final_smoot_AnchorPointsWeight;
    ImGui::SetNextItemWidth(50);
    ImGui::InputFloat("Anchor Weight", &anchorW);
    DevCond.final_smoot_AnchorPointsWeight = (ScalarType)anchorW;
    ImGui::SameLine();
    ImGui::Checkbox("Reproject", &DevCond.final_reproject);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("merge the seam vertices and smooth the borders after the solve");

    ImGui::TextDisabled("Ruling");
    float finalRule = final_ruling_constant;
    ImGui::SetNextItemWidth(100);
    ImGui::InputFloat("Final Ruling Dens Ratio", &finalRule);
    finalRule = std::max(finalRule, 0.2f);
    finalRule = std::min(finalRule, 1.f);
    final_ruling_constant = (ScalarType)finalRule;
    static const char *ruleModeFinal[] = {"Stochastic", "Border"};
    ImGui::SetNextItemWidth(100);
    ImGui::Combo("Rule Mode Final", &RulingModeFinal, ruleModeFinal,
                 IM_ARRAYSIZE(ruleModeFinal));
    ImGui::SameLine();
    ImGui::Checkbox("Arc Length",
                    &BDistanceRulingSampler<ScalarType>::ArcLengthParam());
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Border sampler: parameter = arc length along the border (no distance field)");

    ImGui::TextDisabled("Fixed during the iterations");
    ImGui::Checkbox("Fix All B", &IteFixAllBorder);
    ImGui::SameLine();
    ImGui::Checkbox("Fix All C", &IteFixAllCorner);
    ImGui::SameLine();
    ImGui::Checkbox("Fix All BC", &IteFixBorderCorner);

    ImGui::TextDisabled("Single steps");
    if (ImGui::Button("Remesh"))
      RemeshWithRuling();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("retriangulate the solved surface along the rulings");
    ImGui::SameLine();
    if (ImGui::Button("Parametrise"))
      ParametrizeSolved();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("flatten the patches (UV, needed for the SVG)");
    ImGui::TreePop();
  }

  // previous layout of the DECOMPOSITION / FINAL OPTIMIZATION / ITERATIVE
  // OPTIMIZATION sections
  // ImGui::TextColored(GUISectionColor, "DECOMPOSITION");
  // ImGui::SetNextItemWidth(100);
  // ImGui::InputInt("Samples", &PathSampl.NumSamples);
  // ImGui::Checkbox("Relax Paths", &RelaxPaths);
  // PDeco.relax_paths = RelaxPaths;
  // ImGui::SameLine();
  // ImGui::SetNextItemWidth(80);
  // if (ImGui::InputInt("Dyn Smooth Steps", &DynSmoothSteps))
  // DynSmoothSteps = std::max(0, DynSmoothSteps);
  // PDeco.dynamics_smooth_steps = DynSmoothSteps;
  // // ImGui::Checkbox("Final Remove", &Do_remove);
  // // ImGui::SameLine();
  // // ImGui::Checkbox("Final Split", &PDeco.split_removal);
  // // (final remove always done, final split disabled: -finalsplit to enable)
  // Do_remove = true;

  // ImGui::Separator();
  // ImGui::TextColored(GUISectionColor, "FINAL OPTIMIZATION");
  // float smoothBord = DevCond.final_smooth_BorderSmooth;
  // ImGui::SetNextItemWidth(50);
  // ImGui::InputFloat("F Smooth Bord", &smoothBord);
  // DevCond.final_smooth_BorderSmooth = (ScalarType)smoothBord;
  // ImGui::SameLine();
  // float smoothBend = DevCond.final_smooth_BendingWeight;
  // ImGui::SetNextItemWidth(50);
  // ImGui::InputFloat("F Smooth Bend", &smoothBend);
  // DevCond.final_smooth_BendingWeight = (ScalarType)smoothBend;
  // ImGui::SameLine();
  // ImGui::Checkbox("F Adaptive Bend", &DevCond.final_AdaptiveBend);
  // ImGui::SameLine();
  // ImGui::Checkbox("F Inverse", &DevCond.final_AdaptiveBendInverse);
  // if (ImGui::IsItemHovered())
  // ImGui::SetTooltip("inverted adaptive factor: stronger on the anisotropic patches");

  // float anchorW = DevCond.final_smoot_AnchorPointsWeight;
  // ImGui::SetNextItemWidth(50);
  // ImGui::InputFloat("F Anchor Weight", &anchorW);
  // DevCond.final_smoot_AnchorPointsWeight = (ScalarType)anchorW;
  // ImGui::SameLine();
  // ImGui::Checkbox("F Bilaplacian", &DevCond.final_bilaplacian);
  // ImGui::SameLine();
  // ImGui::Checkbox("F Reproject", &DevCond.final_reproject);

  // float finalRule = final_ruling_constant;
  // ImGui::SetNextItemWidth(100);
  // ImGui::InputFloat("Final Ruling Dens Ratio", &finalRule);
  // finalRule = std::max(finalRule, 0.2f);
  // finalRule = std::min(finalRule, 1.f);
  // final_ruling_constant = (ScalarType)finalRule;

  // static const char *ruleModeFinal[] = {"Stochastic", "Border"};
  // ImGui::SetNextItemWidth(100);
  // ImGui::Combo("Rule Mode Final", &RulingModeFinal, ruleModeFinal,
  // IM_ARRAYSIZE(ruleModeFinal));

  // ImGui::SetNextItemWidth(100);
  // ImGui::InputInt("Smooth Steps", &smooth_steps);
  // ImGui::SameLine();
  // if (ImGui::Button("Smooth"))
  // SmoothPaths();

  // // if (PatchM.NumPatches() != 0) {
  // //   if (ImGui::Button("Update Develop")) {
  // //     ReupdateDevelopFromScratch();
  // //     RemeshWithRuling();
  // //   }
  // // }
  // // (only the iterative one, see Final Ruled Surface)

  // ImGui::TextColored(GUISectionColor, "ITERATIVE OPTIMIZATION");
  // ImGui::SetNextItemWidth(80);
  // ImGui::InputInt("Iteration", &IteOpt);
  // ImGui::SameLine();
  // ImGui::Checkbox("Fix All B", &IteFixAllBorder);
  // ImGui::SameLine();
  // ImGui::Checkbox("Fix All C", &IteFixAllCorner);
  // ImGui::SameLine();
  // ImGui::Checkbox("Fix All BC", &IteFixBorderCorner);
  // // if (ImGui::Button("Update Develop Iterative")) {
  // if ((PatchM.NumPatches() != 0) && ImGui::Button("Final Ruled Surface")) {
  // IterativeReupdateDevelopFromScratch(IteOpt, IteFixAllBorder,
  // IteFixAllCorner, IteFixBorderCorner);
  // RemeshWithRuling();
  // ParametrizeSolved();
  // }
  // ImGui::SameLine();
  // if (ImGui::Button("Remesh")) {
  // RemeshWithRuling();
  // }
  // ImGui::SameLine();
  // if (ImGui::Button("Parametrise")) {
  // ParametrizeSolved();
  // }

  // the old Export window
  ImGui::Separator();
  ImGui::TextColored(GUISectionColor, "EXPORT");
  if (ImGui::Button("Save All Data")) {
    UpdateCurrentDateTimeCompact();
    CreateOutputFolder();
    SaveSetup();
    SaveAll();
  }
  ImGui::SameLine();
  if (ImGui::Button("Save SVG")) {
    SaveSVG();
  }

  // (Step by step removed from the Tools window)
  // // the commands of the old PROCESS PIPELINE, closed by default
  // ImGui::Separator();
  // if (ImGui::CollapsingHeader("Step by step")) {
  // // the field (the Field window has been removed)
  // if (ImGui::Button("Init Field")) {
  // InitFieldByCurvature();
  // SmoothGlobal();
  // }
  // if (has_cross_field) {
  // ImGui::SameLine();
  // if (ImGui::Button("Refine Where needed"))
  // RefineStep();
  // ImGui::SameLine();
  // if (ImGui::Button("Init Graph")) {
  // InitGraph();
  // has_graph = true;
  // showCross = false;
  // }
  // }
  // if (has_cross_field && has_graph) {
  // ImGui::SameLine();
  // if (ImGui::Button("Init Tracing")) {
  // InitTracing();
  // InitPatches();
  // has_init_patches = true;
  // }
  // }
  // if (has_cross_field && has_graph && has_init_patches) {
  // bool path_changed = false;
  // if (ImGui::Button("Add Next")) {
  // bool solved = false;
  // bool added = false;
  // PDeco.AddNextCandidate(solved, added);
  // path_changed = true;
  // }
  // ImGui::SameLine();
  // if (ImGui::Button("Remove")) {
  // PDeco.RemoveNextIfPossible();
  // path_changed = true;
  // }
  // ImGui::SameLine();
  // if (ImGui::Button("Resample")) {
  // PDeco.InitSampling(true);
  // PDeco.RetraceCandidates();
  // }
  // ImGui::SameLine();
  // if (ImGui::Button("Decompose")) {
  // PDeco.Decompose(Do_remove);
  // UpdateColorsAfterPathChange();
  // }
  // if (path_changed) {
  // UpdateColorsAfterPathChange();
  // Geo::getFFAdjacency(DevCond.DData.RefinedFaces, NextFRefinedSolved,
  // NextERefinedSolved);
  // Geo::ComputeNormals(DevCond.DData.RefinedSolvedPos3D,
  // DevCond.DData.RefinedFaces,
  // FaceNormalsRefinedSolved, VertNormalsRefinedSolved);
  // Geo::ComputeNormals(DevCond.DData.RefinedTargetPos3D,
  // DevCond.DData.RefinedFaces,
  // FaceNormalsRefinedTarget, VertNormalsRefinedTarget);
  // }
  // }
  // }

  ImGui::End();
}

bool do_batch = false;

int main(int argc, char *argv[]) {
  std::stringstream commandLineStr;
  for (int i = 0; i < argc; ++i) {
    commandLineStr << argv[i] << " ";
  }
  commandLine = commandLineStr.str();
  // oss<<"Initialized Log Window"<<std::endl;
  // AScene.SetOutputStream(&oss);

  assert(argc >= 2);
  if (argc < 2) {
    std::cout << "ERROR need an input mesh" << std::endl;
    exit(0);
  }

  PathMesh = std::string(argv[1]);

  // // final smoothing weights x4 w.r.t. the DevelopabilityCondition defaults
  // // (border 2, bending 4, anchor 0.5): smoother patch boundaries, measured on
  // // the final developable mesh (-smoothfact still scales these values)
  // DevCond.final_smooth_BorderSmooth = 8;
  // DevCond.final_smooth_BendingWeight = 16;
  // DevCond.final_smoot_AnchorPointsWeight = 0.125;
  // back to the DevelopabilityCondition defaults, use -smoothfact 4 (or the
  // GUI values) for the stronger smoothing

  // more samples by default
  PathSampl.NumSamples = 6000;

  // final split of the paths: disabled by default (-finalsplit to enable)
  // PDeco.split_removal = true;
  PDeco.split_removal = false; // final split disabled (-finalsplit to enable)
  // condition updates of several patches in parallel (same results)
  PDeco.update_threads =
      std::max(1, (int)std::thread::hardware_concurrency());
  // no detailed statistics of the path relaxation (rounds, spacing, timings,
  // reasons of the not moved paths): set to true to see them again
  PDeco.RelaxParam.print_info = false;
  LoadMesh(PathMesh);
  // DesambiguateSamePosVertices<ScalarType>(VertPos,Connectivity,MeshBox.Diag()*0.00001);
  // qualified: unqualified call with explicit template args relies on C++20 ADL
  Geo::DesambiguateSamePosVertices<ScalarType>(VertPos,Connectivity,MeshBox.Diag()*0.00001);
  OriginalVertPos = VertPos;
  OriginalConnectivity = Connectivity;
  ProjectName = RemoveExtension(PathMesh);
  MeshName = GetFilanameNoExtension(PathMesh);

  if (argc > 2) {
    for (int i = 2; i < argc; i++) {
      if (std::string(argv[i]) == std::string("batch")) {
        do_batch = true;
        continue;
      }
      if (GetFileExtension(std::string(argv[i])) == std::string("ffield")) {
        PathField = std::string(argv[i]);
        std::cout << "Loading Field" << PathField.c_str() << std::endl;
        LoadField(PathField);
        std::cout << "DONE" << PathField.c_str() << std::endl;

        if (!has_cross_field)
          std::cout << "ERROR LOADING FIELD" << std::endl;
        continue;
      }
      //            if (std::string(argv[i])==std::string("-dsmooth"))
      //            {
      //                PDeco.dynamic_smooth=true;
      //                continue;
      //            }
      //            if (std::string(argv[i])==std::string("-fsmooth"))
      //            {
      //                if ((i+1)>=argc)continue;
      //                float floatValue;
      //                try {
      //                    // Convert the command-line argument to a float
      //                    floatValue = std::stof(argv[i+1]);
      //                    // Use the float value as needed
      //                    std::cout << "Float value: " << floatValue <<
      //                    std::endl;
      //                } catch (const std::invalid_argument& e) {
      //                    std::cerr << "Invalid argument: " << e.what() <<
      //                    std::endl; continue;
      //                } catch (const std::out_of_range& e) {
      //                    std::cerr << "Out of range error: " << e.what() <<
      //                    std::endl; continue;
      //                }
      //                SParam.GlobalSmoothVal=floatValue;
      //            }
      if (std::string(argv[i]) == std::string("-devel")) {
        if ((i + 1) >= argc)
          continue;
        float floatValue;
        try {
          // Convert the command-line argument to a float
          floatValue = std::stof(argv[i + 1]);
          // Use the float value as needed
          std::cout << "Float value: " << floatValue << std::endl;
        } catch (const std::invalid_argument &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
          continue;
        } catch (const std::out_of_range &e) {
          std::cerr << "Out of range error: " << e.what() << std::endl;
          continue;
        }
        MaxDevErr = floatValue;
      }
      if (std::string(argv[i]) == std::string("-maxs")) {
        if ((i + 1) >= argc)
          continue;
        try {
          // Convert the command-line argument to a int
          MaxSides = std::stoi(argv[i + 1]);
          // Use the float value as needed
          std::cout << "int value: " << MaxSides << std::endl;
        } catch (const std::invalid_argument &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
          continue;
        } catch (const std::out_of_range &e) {
          std::cerr << "Out of range error: " << e.what() << std::endl;
          continue;
        }
      }
      // experiments on the bending smoothness:
      // -optbend W: Smooth Bend weight of the optimization
      // -optadapt N / -finadapt N: adaptive bend 0 off, 1 original, 2 inverted
      if ((std::string(argv[i]) == std::string("-optbend")) && (i + 1 < argc))
        OptBendCLI = std::stof(argv[i + 1]);
      if ((std::string(argv[i]) == std::string("-optadapt")) && (i + 1 < argc))
        OptAdaptCLI = std::stoi(argv[i + 1]);
      if ((std::string(argv[i]) == std::string("-finadapt")) && (i + 1 < argc))
        FinAdaptCLI = std::stoi(argv[i + 1]);
      // -iters N / -iteconv T: final iterations and convergence threshold
      if ((std::string(argv[i]) == std::string("-iters")) && (i + 1 < argc))
        IteOpt = std::stoi(argv[i + 1]);
      if ((std::string(argv[i]) == std::string("-iteconv")) && (i + 1 < argc))
        IteConvergenceThr = std::stod(argv[i + 1]);
      // -bordmono: Border ruling sampler with monotone border parameters
      if (std::string(argv[i]) == std::string("-bordmono"))
        BDistanceRulingSampler<ScalarType>::MonotoneParam() = true;
      // -bordarc: Border ruling sampler with the arc length parameter only
      if (std::string(argv[i]) == std::string("-bordarc"))
        BDistanceRulingSampler<ScalarType>::ArcLengthParam() = true;
      // -threads N: threads of the condition updates (1: serial)
      if ((std::string(argv[i]) == std::string("-threads")) && (i + 1 < argc))
        PDeco.update_threads = std::max(1, std::stoi(argv[i + 1]));
      // -adaptpatch: adaptive bending from the patch average anisotropy (old)
      if (std::string(argv[i]) == std::string("-adaptpatch"))
        DevelopablePatch<ScalarType>::LocalAdaptiveBend() = false;
      // -smoothnoproj: final smoothing of the decomposition without
      // reprojection on the surface (old behavior)
      if (std::string(argv[i]) == std::string("-smoothnoproj"))
        SmoothReproject = false;
      // -symnocheck: old symmetry line removal (no developability check)
      if (std::string(argv[i]) == std::string("-symnocheck"))
        SymmetryCheckDev = false;
      // -ruleopt N: ruling mode of the optimization (0 stochastic, 1 border)
      if (std::string(argv[i]) == std::string("-ruleopt")) {
        if ((i + 1) >= argc)
          continue;
        try {
          RulingModeOpt = std::stoi(argv[i + 1]);
          std::cout << "ruling mode optimization: " << RulingModeOpt << std::endl;
        } catch (const std::exception &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
        }
        continue;
      }
      // -relax / -norelax: enable / disable the final path relaxation
      if (std::string(argv[i]) == std::string("-relax")) {
        RelaxPaths = true;
        continue;
      }
      if (std::string(argv[i]) == std::string("-norelax")) {
        RelaxPaths = false;
        continue;
      }
      // -dss N: smoothing steps around each added path
      if (std::string(argv[i]) == std::string("-dss")) {
        if ((i + 1) >= argc)
          continue;
        try {
          DynSmoothSteps = std::max(0, std::stoi(argv[i + 1]));
          std::cout << "dynamic smooth steps: " << DynSmoothSteps << std::endl;
        } catch (const std::exception &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
        }
        continue;
      }
      // -lrings N: local solve rings when removing paths (-1 global)
      if (std::string(argv[i]) == std::string("-lrings")) {
        if ((i + 1) >= argc)
          continue;
        try {
          LocalUpdateRings = std::max(-1, std::stoi(argv[i + 1]));
          // same setup in the GUI
          LocalSolve = (LocalUpdateRings >= 0);
          if (LocalSolve)
            LocalSolveRings = LocalUpdateRings;
          std::cout << "local solve rings: " << LocalUpdateRings << std::endl;
        } catch (const std::exception &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
        }
        continue;
      }
      // -gauss DEG: enable the Gaussian curvature condition
      if (std::string(argv[i]) == std::string("-gauss")) {
        if ((i + 1) >= argc)
          continue;
        try {
          MaxGaussCurv = std::stof(argv[i + 1]);
          gauss_cond = true;
          std::cout << "max gauss curvature: " << MaxGaussCurv << std::endl;
        } catch (const std::exception &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
        }
        continue;
      }
      if (std::string(argv[i]) == std::string("-smoothfact")) {
        if ((i + 1) >= argc)
          continue;
        try {
          // Convert the command-line argument to a float
          SmoothVal = std::stof(argv[i + 1]);
          // Use the float value as needed
          std::cout << "Float value: " << SmoothVal << std::endl;
        } catch (const std::invalid_argument &e) {
          std::cerr << "Invalid argument: " << e.what() << std::endl;
          continue;
        } catch (const std::out_of_range &e) {
          std::cerr << "Out of range error: " << e.what() << std::endl;
          continue;
        }
        DevCond.final_smooth_BorderSmooth *= SmoothVal;
        DevCond.final_smooth_BendingWeight *= SmoothVal;
        DevCond.final_smoot_AnchorPointsWeight /= SmoothVal;
      }

      if (std::string(argv[i]) == std::string("-symmetry")) {
        Symmetrize = true;
        // continue;
      }

      if (std::string(argv[i]) == std::string("-finalsplit")) {
        PDeco.split_removal = true;
        // continue;
      }
      if (std::string(argv[i]) == std::string("-nofinalsplit")) {
        PDeco.split_removal = false;
        continue;
      }

      if (std::string(argv[i]) == std::string("-svg")) {
        EtractSVG = true;
        // continue;
      }
    }
  }

  if (do_batch) {
    BatchProcess();
  }

  InitGLFW_Window();

  InitIMGui();

  trackball.center = Geo::Point3<float>(0, 0, 0);
  trackball.radius = 1;

  trackballUV.center = Geo::Point3<float>(0, 0, 0);
  trackballUV.radius = 1;

  glewInit();
  // Main loop
  while (!glfwWindowShouldClose(window)) {
    glfwPollEvents();

    // Start the Dear ImGui frame
    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    // ImGui::SetNextWindowPos(ImVec2(20, 20));
#ifdef DEMO_MODE
    SetDecomposeBar();
#else
    // SetDecomposeBar();
    // initial positions (only the first time, then imgui.ini keeps them)
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
    SetConditionsBar();
    ImGui::SetNextWindowPos(ImVec2(10, 330), ImGuiCond_FirstUseEver);
    SetToolsBar();
#endif
    int windowWidth, windowHeight;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
#ifndef DEMO_MODE
    ImGui::SetNextWindowPos(ImVec2((float)windowWidth - 310, 10),
                            ImGuiCond_FirstUseEver);
#endif
// ImGui::SetNextWindowPos(ImVec2(windowWidth-200, 20));
#ifndef DEMO_MODE
    SetRenderBar();
#endif
    // ImGui::Render();

    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    // ImGui::SetNextWindowPos(ImVec2(windowWidth-400, windowHeight-200));

#ifndef DEMO_MODE
    // SetExportBar();  (now in the Tools window)

    // SetFieldBar();   (removed, "Init Field" in Tools / Step by step)
#endif

    ImGui::Render();

    if (!ShowUV)
      GLDrawMesh();
    else
      GLDrawMeshUV();

    // If you are using this code with non-legacy OpenGL header/contexts (which
    // you should not, prefer using imgui_impl_opengl3.cpp!!), you may need to
    // backup/reset/restore other state, e.g. for current shader using the
    // commented lines below.
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

    glfwMakeContextCurrent(window);
    glfwSwapBuffers(window);

    if (do_batch) {
      UpdateCurrentDateTimeCompact();
      CreateOutputFolder();
      SaveScreenShots();
      SaveSetup();
      SaveAll();
      do_batch = false;
      exit(0);
    }
  }

  // Cleanup
  ImGui_ImplOpenGL2_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();

  glfwDestroyWindow(window);
  glfwTerminate();

  return 0;
}
