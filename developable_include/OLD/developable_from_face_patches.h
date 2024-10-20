#ifndef DEVELOPABLE_FROM_FACE_PATCHES
#define DEVELOPABLE_FROM_FACE_PATCHES

#include <point3.h>
#include <point2.h>
#include <set>
#include <utility>
#include <vector>
#include <cross_field.h>

template <class ScalarType> class DevelopableFromPatches {
  
  std::vector<Geo::Point3<ScalarType>> &TargetVertPos;
  std::vector<Geo::Point3<ScalarType>> &SolvedVertPos;
  std::vector<Geo::Point2<ScalarType>> &TargetVertPosUV;
  std::vector<Geo::Point2<ScalarType>> &SolvedVertPosUV;

  std::vector<std::vector<int>> ConnectivityTriMesh;
  std::vector<std::vector<int>> NextFTriM, NextETriM;
  std::vector<int> PatchCorners;
  bool HasUVMapping;
  
  typedef typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;

  std::vector<std::vector<Geo::Point3<ScalarType>>> SubMeshesVertPos3D;
  std::vector<std::vector<std::vector<int>>> SubMeshesFaces;
  std::vector<std::vector<int>> OriginalV;
  std::vector<std::vector<int>> OriginalF;
  std::vector<std::vector<int>> SubMeshesCorners;
  std::vector<std::vector<std::pair<int, int>>> SubMeshDevelopableEdges;
  std::vector<std::vector<BendingConstrType>> SubMeshBendConstrEdges;
  std::vector<std::vector<Geo::Point2<ScalarType>>> SubMeshVertPosUV;
  std::vector<Geo::Point3<ScalarType>> FixedPos;
  
  std::vector<std::pair<int, int>> DevelopableEdges;
  std::vector<BendingConstrType> BendConstrEdges;
  std::vector<Geo::Point3<ScalarType>> RefinedSolvedVertPos;
  std::vector<Geo::Point3<ScalarType>> RefinedTargetVertPos;
  std::vector<std::vector<int>> RefinedConnectivityTriMesh;
  std::vector<Geo::Point2<ScalarType>> RefinedTargetVertPosUV;
  std::vector<Geo::Point2<ScalarType>> RefinedSolvedVertPosUV;
  std::vector<std::vector<int>> NextFTriRefM, NextETriRefM;


  // std::vector<std::vector<Field::CrossF<ScalarType>>> SubMeshCross3D,
  // SubMeshCrossUV; std::vector<std::vector<std::pair<int, int>>>
  // SubMeshDevelopableEdges;

  // std::vector<std::vector<BendingConstrType>> SubMeshBendConstrEdges;

  // // std::vector<Geo::Point3<ScalarType> > BorderPos;
  // std::vector<Geo::Point3<ScalarType>> FixedPos;

  void PrepareSubMeshes() {
    SubMeshesVertPos3D.clear();
    SubMeshesFaces.clear();
    OriginalV.clear();
    OriginalF.clear();
    SubMeshVertPosUV.clear();
    SubMeshesCorners.clear();
    // SubMeshCross3D.clear();
    // SubMeshCrossUV.clear();

    // save all corners positions
    std::set<Geo::Point3<ScalarType>> CornerPosSet;
    for (size_t i = 0; i < PatchCorners.size(); i++) {
      int IndexC = PatchCorners[i];
      assert(IndexC >= 0);
      assert(IndexC < (int)TargetVertPos.size());
      Geo::Point3<ScalarType> Pos = TargetVertPos[IndexC];
      CornerPosSet.insert(Pos);
    }

    // split into submeshes
    SplitByFFConnectedComponenent<ScalarType>(
        TargetVertPos, ConnectivityTriMesh, NextFTriM, NextETriM,
        SubMeshesVertPos3D, SubMeshesFaces, OriginalV, OriginalF);

    int NumComponents = SubMeshesVertPos3D.size();

    // then cycle over each component
    SubMeshVertPosUV.resize(NumComponents);
    // SubMeshCross3D.resize(NumComponents);
    // SubMeshCrossUV.resize(NumComponents);
    for (int c = 0; c < NumComponents; c++) {
      SubMeshesCorners.resize(SubMeshesCorners.size() + 1);

    //   for (size_t f = 0; f < SubMeshesFaces[c].size(); f++) {
    //     int IndexFOrig = OriginalF[c][f];
    //     assert(IndexFOrig >= 0);
    //     assert(IndexFOrig < (int)FaceCurv.size());
    //     SubMeshCross3D[c].push_back(FaceCurv[IndexFOrig]);
    //     assert(IndexFOrig < (int)FaceCurvUV.size());
    //     SubMeshCrossUV[c].push_back(FaceCurvUV[IndexFOrig]);
    //   }

      for (size_t v = 0; v < SubMeshesVertPos3D[c].size(); v++) {
        int IndexVOrig = OriginalV[c][v];
        assert(IndexVOrig >= 0);
        assert(IndexVOrig < (int)TargetVertPosUV.size());
        SubMeshVertPosUV[c].push_back(TargetVertPosUV[IndexVOrig]);
      }

      // then get the sorted boundary (SIMPLIFY!)
      std::vector<std::vector<int>> NextFP, NextEP;
      Geo::getFFAdjacency(SubMeshesFaces[c], NextFP, NextEP);
      std::vector<std::vector<int>> BorderVIdx;
      getBorderSequncesVert(SubMeshesFaces[c], NextFP, NextEP, BorderVIdx);
      assert(BorderVIdx.size() == 1);
      for (size_t i = 0; i < BorderVIdx[0].size(); i++) {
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

    // FIX CORNERS ON BORDER
    std::vector<Geo::Point3<ScalarType>> TestVertPos = TargetVertPos;
    std::vector<std::vector<int>> TestConnectivityTriMesh = ConnectivityTriMesh;
    RemoveDuplicatedVert(TestVertPos, TestConnectivityTriMesh);

    std::vector<size_t> BorderV1;
    std::vector<std::vector<int>> NextF;
    std::vector<std::vector<int>> NextE;
    Geo::getFFAdjacency(TestConnectivityTriMesh, NextF, NextE);
    Geo::getBorderVert(TestConnectivityTriMesh, NextFTriM, BorderV1);
    for (size_t i = 0; i < BorderV1.size(); i++) {
      Geo::Point3<ScalarType> CurrP = TestVertPos[BorderV1[i]];
      if (CornerPosSet.count(CurrP) > 0)
        FixedPos.push_back(CurrP);
    }
  }

  void ParametrizePatches() {
    //    //std::cout<<"Parametrizing"<<std::endl;
    //assert((ParamType >= 0) || (ParamType < 3));

    typename Geo::UVMultiPatchParam<ScalarType>::MultiPatchParameters MPP;
    
    //MPP.ParamType = Geo::UVUtils<ScalarType>::UVArap;
    MPP.ParamType = Geo::UVUtils<ScalarType>::UVLSConformal;
   
    MPP.CornerIdx = PatchCorners;
    MPP.border_size = 0;
    HasUVMapping = Geo::UVMultiPatchParam<ScalarType>::Parametrize(
        TargetVertPos, ConnectivityTriMesh, TargetVertPosUV, MPP);

    //TriMeshBoxUV.Init(TargetVertPosUV);
    // std::cout<<"Done!"<<std::endl;
    SolvedVertPosUV = TargetVertPosUV;

    // RotateCrossesToUV<ScalarType>(TargetVertPos, ConnectivityTriMesh,
    //                               SolvedVertPosUV, FaceCurv, FaceCurvUV);
  }

  void RefineDevelopability() {
    Geo::Box3<ScalarType> TriMeshBox;
    TriMeshBox.Init(TargetVertPos.begin(),TargetVertPos.end());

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

    
    std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>>
        RefinedEPos;
    for (int c = 0; c < NumComponents; c++) {

      assert(c < (int)SubMeshesVertPos3D.size());
      assert(c < (int)SubMeshVertPosUV.size());
      assert(c < (int)SubMeshesFaces.size());
    //   assert(c < (int)SubMeshCross3D.size());
    //   assert(c < (int)SubMeshCrossUV.size());

      Geo::Box2<ScalarType> UVBoxC;
      UVBoxC.Init(SubMeshVertPosUV[c]);
      std::vector<std::pair<int, int>> NewEdges;
      // ScalarType RefStep=UVBoxC.Diag()*0.1;
      ScalarType RefStep = TriMeshBox.Diag() * 0.01;

      std::vector<BendingConstrType> BendingConstr;
      int size_before_ref = SubMeshesVertPos3D[c].size();
      // std::vector<int> LocalOrigToRefined;
      SampleType SType=STBBorderDist;

      //SType = STStochastic;

      // DevelopablePatch<ScalarType>::RefinePatch(
      //     SubMeshesVertPos3D[c], SubMeshVertPosUV[c], SubMeshesFaces[c],
      //     SubMeshCrossUV[c], SubMeshesCorners[c], RefStep, NewEdges,
      //     BendingConstr, SType, false, false);

      Field::CrossF<ScalarType> Cr(Geo::Point3<ScalarType>(1,0,0),
                                   Geo::Point3<ScalarType>(0,1,0),
                                   1,1,Geo::Point3<ScalarType>(0,0,0));
      int sizeF=SubMeshesFaces[c].size();
      std::vector<Field::CrossF<ScalarType>> SubMeshCrossUV(sizeF,Cr);
      
      DevelopablePatch<ScalarType>::RefinePatch(
          SubMeshesVertPos3D[c], SubMeshVertPosUV[c], SubMeshesFaces[c],
          SubMeshCrossUV[c], SubMeshesCorners[c], RefStep, NewEdges,
          BendingConstr, SType, false, false);

      SubMeshDevelopableEdges[c] = NewEdges;
      SubMeshBendConstrEdges[c] = BendingConstr;
      
      //then copy back to the original mesh
      for (size_t i = 0; i < NewEdges.size(); i++) {
        int VIdx0 = NewEdges[i].first;
        int VIdx1 = NewEdges[i].second;
        assert(VIdx0 >= 0);
        assert(VIdx1 >= 0);
        assert(VIdx0 < (int)SubMeshesVertPos3D[c].size());
        assert(VIdx1 < (int)SubMeshesVertPos3D[c].size());
        Geo::Point3<ScalarType> Pos0 = SubMeshesVertPos3D[c][VIdx0];
        Geo::Point3<ScalarType> Pos1 = SubMeshesVertPos3D[c][VIdx1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(
            std::min(Pos0, Pos1), std::max(Pos0, Pos1));
        RefinedEPos.insert(KeyE);
      }

      int size0 = RefinedTargetVertPos.size();
      AppendMesh(RefinedTargetVertPos, RefinedConnectivityTriMesh,
                 SubMeshesVertPos3D[c], SubMeshesFaces[c]);
    
      RefinedTargetVertPosUV.insert(RefinedTargetVertPosUV.end(),
                                    SubMeshVertPosUV[c].begin(),
                                    SubMeshVertPosUV[c].end());
    }

    RefinedSolvedVertPos = RefinedTargetVertPos;
    RefinedSolvedVertPosUV = RefinedTargetVertPosUV;

    Geo::getFFAdjacency(RefinedConnectivityTriMesh, NextFTriRefM, NextETriRefM);

    // then re-add the edges on the complete mesh to visualize the constraints
    for (size_t i = 0; i < RefinedConnectivityTriMesh.size(); i++) {
      assert(RefinedConnectivityTriMesh[i].size() == 3);
      for (size_t j = 0; j < 3; j++) {
        int VIdx0 = RefinedConnectivityTriMesh[i][j];
        int VIdx1 = RefinedConnectivityTriMesh[i][(j + 1) % 3];
        assert(VIdx0 >= 0);
        assert(VIdx1 >= 0);
        assert(VIdx0 < (int)RefinedTargetVertPos.size());
        assert(VIdx1 < (int)RefinedTargetVertPos.size());
        Geo::Point3<ScalarType> Pos0 = RefinedTargetVertPos[VIdx0];
        Geo::Point3<ScalarType> Pos1 = RefinedTargetVertPos[VIdx1];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(
            std::min(Pos0, Pos1), std::max(Pos0, Pos1));
        if (RefinedEPos.count(KeyE) == 0)
          continue;
        DevelopableEdges.push_back(std::pair<int, int>(std::min(VIdx0, VIdx1),
                                                       std::max(VIdx0, VIdx1)));
      }
    }
    std::sort(DevelopableEdges.begin(), DevelopableEdges.end());
    auto last = std::unique(DevelopableEdges.begin(), DevelopableEdges.end());
    DevelopableEdges.erase(last, DevelopableEdges.end());

    int CurrV = 0;
    for (size_t c = 0; c < SubMeshBendConstrEdges.size(); c++) {
      for (size_t i = 0; i < SubMeshBendConstrEdges[c].size(); i++) {
        BendingConstrType NewConstr = SubMeshBendConstrEdges[c][i];
        std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> PosE[3];
        NewConstr.E[0].first += CurrV;
        NewConstr.E[0].second += CurrV;
        NewConstr.E[1].first += CurrV;
        NewConstr.E[1].second += CurrV;
        NewConstr.E[2].first += CurrV;
        NewConstr.E[2].second += CurrV;
        
        BendConstrEdges.push_back(NewConstr);
      }
      CurrV += SubMeshesVertPos3D[c].size();
    }
    // UpdateNormalMesh();
  }

public:

  void InitFromMeshEdges(std::vector<std::pair<int, int>> &PatchEdges,
                         const std::vector<int> &_PatchCorners) {
    std::set<Geo::Point3<ScalarType>> PatchCornersSet;
    for (size_t i = 0; i < _PatchCorners.size(); i++)
      PatchCornersSet.insert(TargetVertPos[_PatchCorners[i]]);

    // then split the mesh
    Geo::getFFAdjacency(ConnectivityTriMesh, NextFTriM, NextETriM);
    SplitMeshFromEdges<ScalarType>(SolvedVertPos, ConnectivityTriMesh,
                                   NextFTriM, NextETriM, PatchEdges);
    TargetVertPos = SolvedVertPos;

    PatchCorners.clear();
    for (size_t i = 0; i < TargetVertPos.size(); i++) {
      if (PatchCornersSet.count(TargetVertPos[i]) > 0)
        PatchCorners.push_back(i);
    }
  }

  void Process() {
    ParametrizePatches();
    PrepareSubMeshes();
    RefineDevelopability();
    // Optimize();
    // FinalSmooth();
  }

  DevelopableFromPatches(std::vector<Geo::Point3<ScalarType>> &_TargetVertPos,
                         std::vector<Geo::Point3<ScalarType>> &_SolvedVertPos,
                         std::vector<Geo::Point2<ScalarType>> &_TargetVertPosUV,
                         std::vector<Geo::Point2<ScalarType>> &_SolvedVertPosUV):
                         TargetVertPos(_TargetVertPos),SolvedVertPos(_SolvedVertPos),
                         TargetVertPosUV(_TargetVertPosUV),SolvedVertPosUV(_SolvedVertPosUV)
  {

  }
};

#endif
