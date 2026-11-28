#ifndef DEVELOPABLE_FROM_FACE_PATCHES
#define DEVELOPABLE_FROM_FACE_PATCHES

#include "IO/io_obj.h"
#include "developable_approximation.h"
#include <UV_param.h>
#include <cassert>
#include <cross_field.h>
#include <iostream>
#include <point2.h>
#include <point3.h>
#include <set>
// #include <sys/_types/_size_t.h>
// macOS-only private header, size_t comes from the standard one
#include <cstddef>
#include <utility>
#include <vector>
#include "tangent_space_smooth.h"
#include <surface_cluster/cluster_operations.h>

template <class ScalarType> class DevelopableFromPatches {

  std::vector<std::vector<int>> ClusterCorners;
  std::vector<std::vector<int>> ClusterFaces;
  DevelopCondidionData<ScalarType> DData;
  std::vector<std::pair<int, int>> PatchBoundaries;

  void
  CreatePatchField(const std::vector<Geo::Point3<ScalarType>> &_VertPos,
                   const std::vector<std::vector<int>> &_Faces,
                   std::vector<Field::CrossF<ScalarType>> &PatchFaceCurvUV) {
    Geo::Point3<ScalarType> D0(1, 0, 0);
    Geo::Point3<ScalarType> D1(0, 1, 0);
    Geo::Point3<ScalarType> Or(0, 0, 0);
    Field::CrossF<ScalarType> BaseCF(D0, D1, 1, 1, Or);
    PatchFaceCurvUV.clear();
    PatchFaceCurvUV.resize(_Faces.size(), BaseCF);
  }

  std::vector<std::vector<Geo::Point3<ScalarType>>> SubmeshPos3D;
  std::vector<std::vector<int>> SubmeshOriginalVert;
  std::vector<std::vector<int>> SubmeshOriginalFaces;
  std::vector<std::vector<Geo::Point2<ScalarType>>> SubmeshPosUV;
  std::vector<std::vector<std::vector<int>>> SubmeshFaces;
  std::vector<std::vector<int>> SubmeshCorners;

  void ParametrizeSubPatches() {

    SubmeshPosUV.clear();
    SubmeshPosUV.resize(SubmeshPos3D.size());
    DData.PerPatchHasParam.resize(SubmeshPos3D.size());
    for (size_t i = 0; i < SubmeshPos3D.size(); i++) {
      DData.PerPatchHasParam[i] =
          Geo::UVParam<ScalarType>::LeastSquaresConformal(
              SubmeshPos3D[i], SubmeshFaces[i], SubmeshPosUV[i]);
      assert(DData.PerPatchHasParam[i]);
      if (!DData.PerPatchHasParam[i])
        std::cout << "Error in Parametrization" << std::endl;
    }
  }

  void InitSubPatches() {

    SubmeshPos3D.clear();
    SubmeshFaces.clear();
    SubmeshOriginalVert.clear();
    SubmeshOriginalFaces.clear();
    SubmeshCorners.clear();

    SubmeshPos3D.resize(ClusterFaces.size());
    SubmeshFaces.resize(ClusterFaces.size());
    SubmeshOriginalVert.resize(ClusterFaces.size());
    SubmeshOriginalFaces.resize(ClusterFaces.size());
    SubmeshCorners.resize(ClusterFaces.size());

    for (size_t i = 0; i < ClusterFaces.size(); i++) {

      // get the submesh
      CopySubMesh<ScalarType>(VertPos, Faces, ClusterFaces[i], SubmeshPos3D[i],
                              SubmeshFaces[i], SubmeshOriginalVert[i],
                              SubmeshOriginalFaces[i]);

      std::set<int> ClusterCornerSet(ClusterCorners[i].begin(),
                                     ClusterCorners[i].end());
      for (size_t j = 0; j < SubmeshOriginalVert[i].size(); j++) {
        int IndexOVert = SubmeshOriginalVert[i][j];
        if (ClusterCornerSet.count(IndexOVert) > 0)
          SubmeshCorners[i].push_back(j);
      }
    }
  }

  void RefineSubMeshWithRuling(ScalarType RefDevStep) {
    DData.Clear();
    DData.PerPatchRefinedPos3D.clear();
    DData.PerPatchRefinedPos3D.resize(SubmeshPos3D.size());

    DData.PerPatchRefinedUVs.clear();
    DData.PerPatchRefinedUVs.resize(SubmeshPos3D.size());

    DData.PerPatchRefinedFaces.clear();
    DData.PerPatchRefinedFaces.resize(SubmeshPos3D.size());

    DData.PerPatchDevelopabilityEdges.clear();
    DData.PerPatchDevelopabilityEdges.resize(SubmeshPos3D.size());

    DData.PerPatchBendingConstr.clear();
    DData.PerPatchBendingConstr.resize(SubmeshPos3D.size());

    for (size_t i = 0; i < SubmeshPos3D.size(); i++) {
      DData.PerPatchRefinedPos3D[i] = SubmeshPos3D[i];
      DData.PerPatchRefinedUVs[i] = SubmeshPosUV[i];
      DData.PerPatchRefinedFaces[i] = SubmeshFaces[i];
      
      std::vector<Field::CrossF<ScalarType>> PatchFaceCurvUV;
      CreatePatchField(SubmeshPos3D[i], SubmeshFaces[i], PatchFaceCurvUV);

      DevelopablePatch<ScalarType>::RefinePatch(
          DData.PerPatchRefinedPos3D[i], DData.PerPatchRefinedUVs[i],
          DData.PerPatchRefinedFaces[i], PatchFaceCurvUV, SubmeshCorners[i],
          RefDevStep, DData.PerPatchDevelopabilityEdges[i],
          DData.PerPatchBendingConstr[i], STBBorderDist);
    }
  }

  void AppendAllRefinedMeshes() {
    DData.RefinedTargetPos3D.clear();
    DData.RefinedSolvedPos3D.clear();
    DData.RefinedFaces.clear();

    for (size_t i = 0; i < DData.PerPatchRefinedPos3D.size(); i++) {

      AppendMesh(DData.RefinedTargetPos3D, DData.RefinedFaces,
                 DData.PerPatchRefinedPos3D[i], DData.PerPatchRefinedFaces[i]);
    }

    DData.RefinedSolvedPos3D = DData.RefinedTargetPos3D;
  }

  void AppendAllDevelConstr() {
    // then map the developabilty constraints
    std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>>
        DevelConstrPos;
    for (size_t i = 0; i < DData.PerPatchDevelopabilityEdges.size(); i++) {
      for (size_t j = 0; j < DData.PerPatchDevelopabilityEdges[i].size(); j++) {
        int VIdx0 = DData.PerPatchDevelopabilityEdges[i][j].first;
        int VIdx1 = DData.PerPatchDevelopabilityEdges[i][j].second;
        assert(VIdx0 >= 0);
        assert(VIdx1 >= 0);
        assert(VIdx0 < (int)DData.PerPatchRefinedPos3D[i].size());
        assert(VIdx1 < (int)DData.PerPatchRefinedPos3D[i].size());
        Geo::Point3<ScalarType> Pos0 = DData.PerPatchRefinedPos3D[i][VIdx0];
        Geo::Point3<ScalarType> Pos1 = DData.PerPatchRefinedPos3D[i][VIdx1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(
            std::min(Pos0, Pos1), std::max(Pos0, Pos1));
        DevelConstrPos.insert(KeyE);
      }
    }

    // then re-add the edges on the complete mesh
    for (size_t i = 0; i < DData.RefinedFaces.size(); i++) {
      assert(DData.RefinedFaces[i].size() == 3);
      for (size_t j = 0; j < 3; j++) {
        int VIdx0 = DData.RefinedFaces[i][j];
        int VIdx1 = DData.RefinedFaces[i][(j + 1) % 3];
        assert(VIdx0 >= 0);
        assert(VIdx1 >= 0);
        assert(VIdx0 < (int)DData.RefinedTargetPos3D.size());
        assert(VIdx1 < (int)DData.RefinedTargetPos3D.size());
        Geo::Point3<ScalarType> Pos0 = DData.RefinedTargetPos3D[VIdx0];
        Geo::Point3<ScalarType> Pos1 = DData.RefinedTargetPos3D[VIdx1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(
            std::min(Pos0, Pos1), std::max(Pos0, Pos1));
        if (DevelConstrPos.count(KeyE) == 0)
          continue;
        DData.SolvedDevelopabilityEdges.push_back(std::pair<int, int>(
            std::min(VIdx0, VIdx1), std::max(VIdx0, VIdx1)));
      }
    }
    std::sort(DData.SolvedDevelopabilityEdges.begin(),
              DData.SolvedDevelopabilityEdges.end());
    auto last = std::unique(DData.SolvedDevelopabilityEdges.begin(),
                            DData.SolvedDevelopabilityEdges.end());
    DData.SolvedDevelopabilityEdges.erase(
        last, DData.SolvedDevelopabilityEdges.end());
  }

  void AppendAllBendingConstr() {
    typedef
        typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;

    int CurrV = 0;
    DData.SolvedBendingConstr.clear();
    for (size_t c = 0; c < DData.PerPatchBendingConstr.size(); c++) {
      // if (PatchM.isEmpty(c))
      //     continue;
      for (size_t i = 0; i < DData.PerPatchBendingConstr[c].size(); i++) {
        BendingConstrType NewConstr = DData.PerPatchBendingConstr[c][i];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> PosE[3];
        NewConstr.E[0].first += CurrV;
        NewConstr.E[0].second += CurrV;
        NewConstr.E[1].first += CurrV;
        NewConstr.E[1].second += CurrV;
        NewConstr.E[2].first += CurrV;
        NewConstr.E[2].second += CurrV;
        DData.SolvedBendingConstr.push_back(NewConstr);
      }
      CurrV += DData.PerPatchRefinedPos3D[c].size();
    }
  }

  void SolvingStep() {
    AppendAllRefinedMeshes();
    DevelopablePatch<ScalarType>::MakeConsistentAlongEdges(
        DData.RefinedTargetPos3D, DData.RefinedFaces);

    DData.RefinedSolvedPos3D = DData.RefinedTargetPos3D;

    AppendAllDevelConstr();

    AppendAllBendingConstr();

    DevelopableApproximation<ScalarType> DevApprox(
        DData.RefinedTargetPos3D, DData.RefinedSolvedPos3D, DData.RefinedFaces,
        DData.SolvedDevelopabilityEdges, DData.SolvedBendingConstr);

    //   // get the ones to be fixed
    std::vector<Geo::Point3<ScalarType>> ToFixPos;
    //   //GetFixedPos(PatchM, ToFixPos);

    std::vector<Geo::Point3<ScalarType>> AnchorPos;
    //   //GetAnchorPos(PatchM, AnchorPos);

    ScalarType final_smooth_BorderSmooth = 2;
    ScalarType final_smooth_BendingWeight = 4.0;
    ScalarType final_smoot_AnchorPointsWeight = 0.5;
    ScalarType final_bilaplacian = true;
    ScalarType final_AdaptiveBend = true;

    DevApprox.WeightBorderSmooth = final_smooth_BorderSmooth; // 0.5;
    // DevApprox.BendingWeight=final_smooth_BendingWeight;//2;
    DevApprox.BendingSmoothWeight = final_smooth_BendingWeight; // 2;
    DevApprox.WeightSideAnchor = final_smoot_AnchorPointsWeight;
    // DevApprox.Bilaplacian=bilaplacian;
    DevApprox.BilaplacianBorder = final_bilaplacian;
    DevApprox.AdaptiveBend = final_AdaptiveBend;

    std::vector<int> BoundIdx;
    std::vector<Geo::Point3<ScalarType>> BoundPos;
    DevApprox.Init(ToFixPos, AnchorPos, BoundIdx, BoundPos);
    bool isOK = DevApprox.CheckLinearConstr();
    if (!isOK) {
      std::cout << "Error LIN CONSTR !!!!" << std::endl;
      exit(0);
    }

    std::cout << "Solving..." << std::endl;
    DevApprox.Solve();
    std::cout << "Solved" << std::endl;

    bool final_reproject = true;
    if (final_reproject)
      DevApprox.FinalReproject();

    //   }

    //   if (writeDebug)
    //       std::cout << "remapping back" << std::endl;

    // std::cout<<"Post 0 "<<std::endl;
    // then map back to the unrefined mesh

    std::map<Geo::Point3<ScalarType>, int> PosToIDX;
    for (size_t i = 0; i < DData.RefinedTargetPos3D.size(); i++)
      PosToIDX[DData.RefinedTargetPos3D[i]] = i;

    SolvedVertPos.clear();
    for (size_t i = 0; i < VertPos.size(); i++) {
      assert(PosToIDX.count(VertPos[i]) > 0);
      int IndexV = PosToIDX[VertPos[i]];
      assert(IndexV >= 0);
      assert(IndexV < DData.RefinedSolvedPos3D.size());
      SolvedVertPos.push_back(DData.RefinedSolvedPos3D[IndexV]);
    }

  }

  void SmoothStep(bool FixBorderCorner = true) {
    typename Geo::Local_Param_Smooth<ScalarType>::UVSmoothParam UVP;
    UVP.FeatureLines = PatchBoundaries;

    std::vector<std::vector<int>> ClusterCorners;
    std::set<int> CornerSet;
    for (size_t i = 0; i < ClusterCorners.size(); i++)
      CornerSet.insert(ClusterCorners[i].begin(), ClusterCorners[i].end());

    std::vector<size_t> BorderV;
    Geo::getBorderVert(Faces,BorderV);

    for (size_t i = 0; i < BorderV.size(); i++) {
      if (CornerSet.count(BorderV[i]) == 0)
        continue;
      UVP.Fixed.push_back(BorderV[i]);
    }
    Geo::Local_Param_Smooth<ScalarType>::Smooth(VertPos, Faces, UVP);
    // const std::vector<std::vector<int>> &_ClusterFaces
  }

  void ProcessStep(ScalarType RefDevStep) {
    InitSubPatches();
    std::cout << "PARAMETRIZING" << std::endl;
    ParametrizeSubPatches();
    std::cout << "REFINING" << std::endl;
    RefineSubMeshWithRuling(RefDevStep);
    std::cout << "SOLVING" << std::endl;
    SolvingStep();
  }

  void Iterate(ScalarType RefDevStep, int iteN, bool FixBorderCorner = true) {
    std::vector<Geo::Point3<ScalarType>> SavedVertPos = VertPos;
    VertPos = SolvedVertPos;
    for (int s = 0; s < iteN; s++) {
      std::cout<<"Smoothing"<<std::endl;
      SmoothStep(FixBorderCorner);
      WriteOBJ("testSmooth.obj",VertPos, Faces);
      std::cout<<"Re Updating"<<std::endl;
      ProcessStep(RefDevStep);
    }

    VertPos = SavedVertPos;
  }

public:
  // the initial mesh
  std::vector<Geo::Point3<ScalarType>> VertPos;
  std::vector<Geo::Point3<ScalarType>> SolvedVertPos;
  std::vector<std::vector<int>> Faces;

  // the refined mesh
  std::vector<Geo::Point3<ScalarType>> RefinedRestPos;
  std::vector<Geo::Point3<ScalarType>> RefinedSolvedPos;
  std::vector<std::vector<int>> RefinedFaces;
  std::vector<std::pair<int, int>> SolvedDevelopabilityEdges;

  // the final remeshed mesh
  std::vector<Geo::Point3<ScalarType>> RemeshedSolvedVertPos;
  std::vector<std::vector<int>> RemeshedSolvedFaces;
  std::vector<Geo::Point3<ScalarType>> FaceNormalsRemeshedSolved;

  void Process(const std::vector<Geo::Point3<ScalarType>> &_VertPos,
               const std::vector<std::vector<int>> &_Faces,
               const std::vector<std::vector<int>> &_ClusterFaces,
               const std::vector<std::vector<int>> &_ClusterCorners,
               ScalarType RefDevStep,
               int IteNum=3) {

    VertPos = _VertPos;
    Faces = _Faces;
    ClusterCorners = _ClusterCorners;
    ClusterFaces = _ClusterFaces;

    PatchBoundaries.clear();
    Geo::ClusterOperations<ScalarType>::GetBorderCluster(ClusterFaces, Faces,
                                                         PatchBoundaries);

    // InitSubPatches();
    // std::cout << "PARAMETRIZING" << std::endl;
    // ParametrizeSubPatches();
    // std::cout << "REFINING" << std::endl;
    // RefineSubMeshWithRuling(RefDevStep);
    // std::cout << "SOLVING" << std::endl;
    // SolvingStep();

    ProcessStep(RefDevStep);
    if (IteNum>0)
      Iterate(RefDevStep,IteNum);

    std::cout << "REMESHING DEVELOPABLE" << std::endl;
    DevelopableRemesh<ScalarType>::RemeshWithRuling(
        DData.RefinedSolvedPos3D, DData.RefinedFaces,
        DData.SolvedDevelopabilityEdges, RemeshedSolvedVertPos,
        RemeshedSolvedFaces, FaceNormalsRemeshedSolved);

    // update the export MESH
    RefinedRestPos = DData.RefinedTargetPos3D;
    RefinedSolvedPos = DData.RefinedSolvedPos3D;
    RefinedFaces = DData.RefinedFaces;
    SolvedDevelopabilityEdges = DData.SolvedDevelopabilityEdges;
  }

  DevelopableFromPatches() {}
};

#endif
