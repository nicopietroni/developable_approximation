#ifndef DEVELOPABILITY_DECOMPOSITION_CONDITION
#define DEVELOPABILITY_DECOMPOSITION_CONDITION

#include <cstddef>
#include <iostream>
#include <vector>
#include <field_graph/patch_managing.h>
#include <field_graph/basic_decomposition_conditions.h>
#include "IO/io_obj.h"
#include "developable_patch.h"
#include "developable_approximation.h"
#include <UV_param.h>
#include <point2.h>
#include <point3.h>
#include <UV_distortion.h>
#include <UV_utils.h>
#include <mesh_functions.h>

#define MINDIST 0.5

template <class ScalarType>
struct DevelopCondidionData
{
    // std::vector<bool> PerPatchHasParam;
    // (char: the patches are updated in parallel, a vector<bool> packs bits)
    std::vector<char> PerPatchHasParam;

    typedef typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;

    std::vector<std::vector<Geo::Point3<ScalarType>>> PerPatchRefinedPos3D;
    std::vector<std::vector<Geo::Point2<ScalarType>>> PerPatchRefinedUVs;
    std::vector<std::vector<std::vector<int>>> PerPatchRefinedFaces;
    std::vector<std::vector<std::pair<int, int>>> PerPatchDevelopabilityEdges;
    std::vector<std::vector<BendingConstrType>> PerPatchBendingConstr;

    std::vector<ScalarType> SolvedVertDistances;
    std::vector<ScalarType> SolvedFaceDistances;

    std::vector<std::pair<int, int>> SolvedDevelopabilityEdges;
    std::vector<BendingConstrType> SolvedBendingConstr;
    std::vector<Geo::Point3<ScalarType>> RefinedTargetPos3D;
    std::vector<Geo::Point3<ScalarType>> RefinedSolvedPos3D;
    std::vector<std::vector<int>> RefinedFaces;

    // refined target position -> last solved position, used by the local
    // update to keep the solution outside the region
    std::map<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> RefinedTargetToSolved;

    // false when the last global update made some patch of its region (other
    // than the last updated ones) exceed the max error, see
    // IsCorrectAfterGlobalData
    bool OthersOk = true;

    void Clear()
    {
       PerPatchHasParam.clear();
       PerPatchRefinedPos3D.clear();
       PerPatchRefinedUVs.clear();
       PerPatchRefinedFaces.clear();
       PerPatchDevelopabilityEdges.clear();
       PerPatchBendingConstr.clear();
       SolvedVertDistances.clear();
       SolvedFaceDistances.clear();
       SolvedDevelopabilityEdges.clear();
       SolvedBendingConstr.clear();
       RefinedTargetPos3D.clear();
       RefinedSolvedPos3D.clear();
       RefinedFaces.clear();
       RefinedTargetToSolved.clear();
       OthersOk = true;
    }
};

template <class ScalarType>
class DevelopabilityCondition : public Geo::PatchCondition<ScalarType>
{
    // PER PATCH INFO

    typedef typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;

public:
    DevelopCondidionData<ScalarType> DData;

    std::vector<Geo::Point3<ScalarType>> &SolvedPos3D;
    std::vector<Geo::Point3<ScalarType>> TargetPos3D;
    std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> TargetFeatures3D;

    std::vector<std::vector<int>> &Faces;
    std::vector<Field::CrossF<ScalarType>> &VertCurv;
    std::vector<Field::CrossF<ScalarType>> &FaceCurv;

    ScalarType MaxErr;
    ScalarType RefDevStep;
    // ARAP of each patch stops when converged (see UVParam::Arap),
    // 0 = always the max number of iterations (old behaviour)
    ScalarType ArapConvergenceThr = 0;
    // global data update after a change of the patches (the last updated ones
    // of PatchManaging): -1 the whole mesh, otherwise only the changed patches
    // plus GlobalRings rings of neighbours; the global conditions are checked
    // on the same region. The final optimization (final_smooth) is global.
    int GlobalRings = -1;
    // final optimization: the patches that cannot be parametrized are kept
    // without rulings instead of failing the whole solve (the iterative final
    // turns it off after the first step: there a failure means that the
    // smoothing broke the patch, and the previous step is kept)
    bool keep_unparam_patches = true;
    // final optimization: corners attracted to their target position and
    // border smoothing not crossing the corners (no hooks near the corners)
    // ScalarType final_corner_proximity = 1;
    // (1 was too weak against the developability: the corners still moved and
    // the border made a kink next to them; tested on Yas 100 and 10000 same)
    ScalarType final_corner_proximity = 1000;
    bool final_border_stop_at_corners = true;

    // ScalarType Percentile;
    bool final_smooth;
    bool final_reproject;
    bool make_border_consistent;

    bool opt_bilaplacian;
    bool opt_AdaptiveBend;
    bool opt_AdaptiveBendInverse = false;
    ScalarType opt_smooth_BorderSmooth;
    ScalarType opt_smooth_BendingWeight;
    ScalarType opt_smoot_AnchorPointsWeight;

    bool final_bilaplacian;
    bool final_AdaptiveBend;
    bool final_AdaptiveBendInverse = false;
    ScalarType final_smooth_BorderSmooth;
    ScalarType final_smooth_BendingWeight;
    ScalarType final_smoot_AnchorPointsWeight;

    bool writeDebug;
    bool saveDbg = false;
    typename Geo::UVUtils<ScalarType>::UVType ParamType;
    // int MaxSides;

    // save and restore status
    DevelopCondidionData<ScalarType> DDataOld;
    std::vector<Geo::Point3<ScalarType>> SolvedPos3DOld;
    std::vector<std::vector<int>> FacesOld;

    SampleType SType;

    // void GetSolvedTOOriginal(std::vector<int> &SolvedToOriginal)
    // {

    // }

    virtual void SaveStatus() override
    {
        DDataOld = DData;
        SolvedPos3DOld = SolvedPos3D;
        FacesOld = Faces;
    }

    // new library: the decomposer calls SaveStatus/RestoreStatus only if
    // at least one condition asks for it, otherwise it re-updates the patches.
    // The developable data must be saved and restored, not re-updated.
    virtual bool NeedSaveStatus() const override
    {
        return true;
    }

    virtual void RestoreStatus() override
    {
        DData = DDataOld;
        SolvedPos3D = SolvedPos3DOld;
        Faces = FacesOld;
    }

    virtual void UpdatePatchIndex(std::map<int, int> &PatchIdxRemap) override
    {

        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedPos3D.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedUVs.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedFaces.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchDevelopabilityEdges.size());

        // std::vector<bool> New_PerPatchHasParam;
        std::vector<char> New_PerPatchHasParam;
        std::vector<std::vector<Geo::Point3<ScalarType>>> New_PerPatchRefinedPos3D;
        std::vector<std::vector<Geo::Point2<ScalarType>>> New_PerPatchRefinedUVs;
        std::vector<std::vector<std::vector<int>>> New_PerPatchRefinedFaces;
        std::vector<std::vector<std::pair<int, int>>> New_PerPatchDevelopabilityEdges;
        std::vector<std::vector<BendingConstrType>> New_PerPatchBendingConstr;

        for (int i = 0; i < DData.PerPatchHasParam.size(); i++)
        {
            int OldPatchIDx = i;

            // if no index, was an empty patcj
            if (PatchIdxRemap.count(OldPatchIDx) == 0)
                continue;

            int NewPatchIDx = PatchIdxRemap[OldPatchIDx];

            // allocate if needed
            if (New_PerPatchHasParam.size() < (NewPatchIDx + 1))
            {
                New_PerPatchHasParam.resize(NewPatchIDx + 1);
                New_PerPatchRefinedPos3D.resize(NewPatchIDx + 1);
                New_PerPatchRefinedUVs.resize(NewPatchIDx + 1);
                New_PerPatchRefinedFaces.resize(NewPatchIDx + 1);
                New_PerPatchDevelopabilityEdges.resize(NewPatchIDx + 1);
                New_PerPatchBendingConstr.resize(NewPatchIDx + 1);
            }

            New_PerPatchHasParam[NewPatchIDx] = DData.PerPatchHasParam[OldPatchIDx];
            New_PerPatchRefinedPos3D[NewPatchIDx] = DData.PerPatchRefinedPos3D[OldPatchIDx];
            New_PerPatchRefinedUVs[NewPatchIDx] = DData.PerPatchRefinedUVs[OldPatchIDx];
            New_PerPatchRefinedFaces[NewPatchIDx] = DData.PerPatchRefinedFaces[OldPatchIDx];
            New_PerPatchDevelopabilityEdges[NewPatchIDx] = DData.PerPatchDevelopabilityEdges[OldPatchIDx];
            New_PerPatchBendingConstr[NewPatchIDx] = DData.PerPatchBendingConstr[OldPatchIDx];
        }

        DData.PerPatchHasParam = New_PerPatchHasParam;
        DData.PerPatchRefinedPos3D = New_PerPatchRefinedPos3D;
        DData.PerPatchRefinedUVs = New_PerPatchRefinedUVs;
        DData.PerPatchRefinedFaces = New_PerPatchRefinedFaces;
        DData.PerPatchDevelopabilityEdges = New_PerPatchDevelopabilityEdges;
        DData.PerPatchBendingConstr = New_PerPatchBendingConstr;
    }

    void UpdateSubPatchPosFrom(Geo::PatchManaging<ScalarType> &PatchM,
                               const std::vector<Geo::Point3<ScalarType>> &NewVertPos)
    {
        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            if (PatchM.isEmpty(i))
                continue;
            for (size_t j = 0; j < PatchM.PData.SubPatchVertToOriginal[i].size(); j++)
            {
                int IndexVOrig = PatchM.PData.SubPatchVertToOriginal[i][j];
                PatchM.PData.SubPatchVertPos[i][j] = NewVertPos[IndexVOrig];
            }
        }
    }

    // the update of a patch writes only its own data (allocated before)
    bool ParallelUpdate() const override { return true; }

    void PrepareParallelUpdate(const Geo::PatchManaging<ScalarType> &PatchM,
                               const std::vector<int> &Patches) override
    {
        (void)PatchM;
        int MaxIdx = -1;
        for (size_t i = 0; i < Patches.size(); i++)
            MaxIdx = std::max(MaxIdx, Patches[i]);
        if (MaxIdx >= (int)DData.PerPatchHasParam.size())
        {
            DData.PerPatchRefinedPos3D.resize(MaxIdx + 1);
            DData.PerPatchRefinedUVs.resize(MaxIdx + 1);
            DData.PerPatchRefinedFaces.resize(MaxIdx + 1);
            DData.PerPatchDevelopabilityEdges.resize(MaxIdx + 1);
            DData.PerPatchHasParam.resize(MaxIdx + 1, false);
            DData.PerPatchBendingConstr.resize(MaxIdx + 1);
        }
    }

    void UpdatePatchData(const Geo::PatchManaging<ScalarType> &PatchM,
                         const int &IndexPatch) override
    {
        assert(IndexPatch < PatchM.NumPatches());
        assert(RefDevStep > 0);

        // if (writeDebug)
        // {
        //     std::cout<<std::endl<<std::endl;
        //     std::cout<<"*** Updating Patch "<<IndexPatch<<std::endl;
        //     std::cout<<"current allocated Size "<<DData.PerPatchHasParam.size()<<std::endl;

        //     std::cout<<"--------"<<std::endl;
        //     for (size_t i=0;i<DData.PerPatchHasParam.size();i++)
        //     {
        //         std::cout<<"*** 0-Has Param  "<<DData.PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
        //     }
        // }

        // allocate if needed
        if (IndexPatch >= DData.PerPatchHasParam.size())
        {
            DData.PerPatchRefinedPos3D.resize(IndexPatch + 1);
            DData.PerPatchRefinedUVs.resize(IndexPatch + 1);
            DData.PerPatchRefinedFaces.resize(IndexPatch + 1);
            DData.PerPatchDevelopabilityEdges.resize(IndexPatch + 1);
            DData.PerPatchHasParam.resize(IndexPatch + 1, false);
            DData.PerPatchBendingConstr.resize(IndexPatch + 1);
        }
        // if (writeDebug)
        // {
        //     std::cout<<"--------"<<std::endl;
        //     for (size_t i=0;i<DData.PerPatchHasParam.size();i++)
        //     {
        //         std::cout<<"*** 1-Has Param  "<<DData.PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
        //     }
        // }
        // can't be parametrized in that case
        if ((!PatchM.isDiskLike(IndexPatch)) ||
            (PatchM.NumBorders(IndexPatch) != 1) ||
            PatchM.HasSpikeCorner(IndexPatch) ||
            PatchM.HasConcaveCorner(IndexPatch) /*||
                ((MaxSides>0)&&(PatchM.NumCorners(IndexPatch)>MaxSides))*/
        )
        {
            // PatchM.
            // PatchM.WriteStats(IndexPatch);
            DData.PerPatchHasParam[IndexPatch] = false;
            if (saveDbg)
            {
                // if (!PatchM.isDiskLike(IndexPatch))std::cout<<"Not Disk Like"<<std::endl;
                // if (PatchM.NumBorders(IndexPatch) != 1)std::cout<<"Not 1 Border"<<std::endl;
                // if (PatchM.HasSpikeCorner(IndexPatch))std::cout<<"Has Spike"<<std::endl;
                // if (PatchM.HasConcaveCorner(IndexPatch))std::cout<<"Has Concave"<<std::endl;
                PatchM.WriteStats(IndexPatch);

                std::string testUV = "UnsolvedPatch_" + std::to_string(IndexPatch) + ".obj";
                WriteOBJ(testUV, PatchM.PData.SubPatchVertPos[IndexPatch], PatchM.PData.SubPatchFaces[IndexPatch]);
                //exit(0);
            }
            return;
        }

        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedPos3D.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedUVs.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedFaces.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchDevelopabilityEdges.size());

        // at least one face
        assert(PatchM.PData.SubPatchVertPos[IndexPatch].size() >= 3);
        assert(PatchM.PData.SubPatchFaces[IndexPatch].size() >= 1);

        // parametrize the subpatch
        std::vector<Geo::Point2<ScalarType>> UVPatch;
        if (ParamType == Geo::UVUtils<ScalarType>::UVArap)
            // DData.PerPatchHasParam[IndexPatch] = Geo::UVParam<ScalarType>::Arap(PatchM.PData.SubPatchVertPos[IndexPatch],
            //                                                                     PatchM.PData.SubPatchFaces[IndexPatch],
            //                                                                     UVPatch);
            DData.PerPatchHasParam[IndexPatch] = Geo::UVParam<ScalarType>::Arap(PatchM.PData.SubPatchVertPos[IndexPatch],
                                                                                PatchM.PData.SubPatchFaces[IndexPatch],
                                                                                UVPatch, true, 100,
                                                                                ArapConvergenceThr);
        else
            DData.PerPatchHasParam[IndexPatch] = Geo::UVParam<ScalarType>::LeastSquaresConformal(PatchM.PData.SubPatchVertPos[IndexPatch],
                                                                                                 PatchM.PData.SubPatchFaces[IndexPatch],
                                                                                                 UVPatch);
        if (saveDbg)
        {
            std::string testUV = "UV_" + std::to_string(IndexPatch) + ".obj";
            WriteOBJ(testUV, UVPatch, PatchM.PData.SubPatchFaces[IndexPatch]);
            //exit(0);
        }

        ScalarType dist = Geo::UVDistortion<ScalarType>::ComputeAvgDistortion(PatchM.PData.SubPatchVertPos[IndexPatch],
                                                                              UVPatch,
                                                                              PatchM.PData.SubPatchFaces[IndexPatch],
                                                                              Geo::UVDistortion<ScalarType>::AngleDist);

        bool IsBijective = Geo::UVUtils<ScalarType>::Bijective(UVPatch, PatchM.PData.SubPatchFaces[IndexPatch]);
        if (!IsBijective)//||(dist>0.5))
        {
            DData.PerPatchHasParam[IndexPatch] = false;
            return;
        }

        // WriteOBJ("UVTest.obj",UVPatch,PatchM.SubPatchFaces[IndexPatch]);

        assert(DData.PerPatchHasParam[IndexPatch]);

        if (writeDebug)
        {
            std::cout << "--------" << std::endl;
            for (size_t i = 0; i < DData.PerPatchHasParam.size(); i++)
            {
                if (PatchM.isEmpty(i))
                    continue;
                std::cout << "*** 2-Has Param  " << DData.PerPatchHasParam[i] << " Empty " << PatchM.isEmpty(i) << std::endl;
            }
        }

        // then refine to include ruling lines
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(UVPatch);
        // ScalarType RefStep_min=UVBox.Diag()*0.02;
        // ScalarType RefStep_min1=AvgEdgeLen(UVPatch,PatchM.SubPatchFaces[IndexPatch])/2;
        //         std::cout<<"RefStep_min:"<<RefStep_min<<std::endl;
        //         std::cout<<"RefStep_min1:"<<RefStep_min1<<std::endl;

        // ScalarType RefStep_min=AvgEdgeLen(UVPatch,PatchM.SubPatchFaces[IndexPatch])/2;
        // copy the ones need to be refined
        DData.PerPatchRefinedPos3D[IndexPatch] = PatchM.PData.SubPatchVertPos[IndexPatch];
        DData.PerPatchRefinedUVs[IndexPatch] = UVPatch;
        DData.PerPatchRefinedFaces[IndexPatch] = PatchM.PData.SubPatchFaces[IndexPatch];

        // MUST BE INITIALIZED IF USED
        //        std::vector<Field::CrossF<ScalarType> > PatchVertCurvUV;
        //        for (size_t i=0;i<PatchM.PData.SubPatchVertToOriginal[IndexPatch].size();i++)
        //        {
        //            int IndexV=PatchM.PData.SubPatchVertToOriginal[IndexPatch][i];
        //            PatchVertCurvUV.push_back(VertCurv[IndexV]);
        //        }
        std::vector<Field::CrossF<ScalarType>> PatchFaceCurvUV;
        for (size_t i = 0; i < PatchM.PData.SubPatchFacesToOriginal[IndexPatch].size(); i++)
        {
            int IndexF = PatchM.PData.SubPatchFacesToOriginal[IndexPatch][i];
            PatchFaceCurvUV.push_back(FaceCurv[IndexF]);
        }

        assert(PatchM.PData.PatchCorners[IndexPatch].size() == 1);
        std::vector<int> CurrPatchCorners = PatchM.PData.PatchCorners[IndexPatch][0];

        //        bool printDBG=false;
        //        if (IndexPatch==48)
        //        {
        //            printDBG=true;
        //            WriteOBJ("test.obj",PerPatchRefinedPos3D[IndexPatch],
        //                     PerPatchRefinedFaces[IndexPatch]);
        //            WriteOBJ("testUV.obj",
        //                     PerPatchRefinedUVs[IndexPatch],
        //                     PerPatchRefinedFaces[IndexPatch]);
        //        }

        // WriteOBJ("testBoia.obj",DData.RefinedSolvedPos3D,DData.RefinedFaces);

        DevelopablePatch<ScalarType>::RefinePatch(DData.PerPatchRefinedPos3D[IndexPatch],
                                                  DData.PerPatchRefinedUVs[IndexPatch],
                                                  DData.PerPatchRefinedFaces[IndexPatch],
                                                  PatchFaceCurvUV,
                                                  CurrPatchCorners,
                                                  RefDevStep,
                                                  DData.PerPatchDevelopabilityEdges[IndexPatch],
                                                  DData.PerPatchBendingConstr[IndexPatch], SType);
    }

    void UpdatePatchDataFromSubMesh(const std::vector<Geo::Point3<ScalarType>> &SubmeshPos,
                                    const std::vector<std::vector<int> > &SubmeshFaces,
                                    const std::vector<int> &SubMeshCorners,
                                    const int &IndexPatch)
    {
    
        // allocate if needed
        if (IndexPatch >= DData.PerPatchHasParam.size())
        {
            DData.PerPatchRefinedPos3D.resize(IndexPatch + 1);
            DData.PerPatchRefinedUVs.resize(IndexPatch + 1);
            DData.PerPatchRefinedFaces.resize(IndexPatch + 1);
            DData.PerPatchDevelopabilityEdges.resize(IndexPatch + 1);
            DData.PerPatchHasParam.resize(IndexPatch + 1, false);
            DData.PerPatchBendingConstr.resize(IndexPatch + 1);
        }
       
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedPos3D.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedUVs.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchRefinedFaces.size());
        assert(DData.PerPatchHasParam.size() == DData.PerPatchDevelopabilityEdges.size());

        // at least one face
        assert(SubmeshPos.size() >= 3);
        assert(SubmeshFaces.size() >= 1);

        // parametrize the subpatch
        // std::cout<<"PARAMETRIZING"<<std::endl;
        // WriteOBJ("testpara.obj",SubmeshPos,SubmeshFaces);
        std::vector<Geo::Point2<ScalarType>> UVPatch;
        // if (ParamType == Geo::UVUtils<ScalarType>::UVArap)
        //     DData.PerPatchHasParam[IndexPatch] = Geo::UVParam<ScalarType>::Arap(SubmeshPos,SubmeshFaces,UVPatch);
        // else
            DData.PerPatchHasParam[IndexPatch] = Geo::UVParam<ScalarType>::LeastSquaresConformal(SubmeshPos,SubmeshFaces,UVPatch);
        
        assert(DData.PerPatchHasParam[IndexPatch]);
        
         // then refine to include ruling lines
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(UVPatch);

        // copy the ones need to be refined
        DData.PerPatchRefinedPos3D[IndexPatch] = SubmeshPos;
        DData.PerPatchRefinedUVs[IndexPatch] = UVPatch;
        DData.PerPatchRefinedFaces[IndexPatch] = SubmeshFaces;
        
        Geo::Point3<ScalarType> D0(1,0,0);
        Geo::Point3<ScalarType> D1(0,1,0);
        Geo::Point3<ScalarType> Or(0,0,0);  
        Field::CrossF<ScalarType> BaseCF(D0,D1,1, 1,Or);
        std::vector<Field::CrossF<ScalarType>> PatchFaceCurvUV;
        PatchFaceCurvUV.resize(SubmeshFaces.size(),BaseCF);
        // for (size_t i = 0; i < PatchM.PData.SubPatchFacesToOriginal[IndexPatch].size(); i++)
        // {
        //     int IndexF = PatchM.PData.SubPatchFacesToOriginal[IndexPatch][i];
        //     PatchFaceCurvUV.push_back(FaceCurv[IndexF]);
        // }

        //std::cout<<"REFINING"<<std::endl;
        DevelopablePatch<ScalarType>::RefinePatch(DData.PerPatchRefinedPos3D[IndexPatch],
                                                  DData.PerPatchRefinedUVs[IndexPatch],
                                                  DData.PerPatchRefinedFaces[IndexPatch],
                                                  PatchFaceCurvUV,
                                                  SubMeshCorners,
                                                  RefDevStep,
                                                  DData.PerPatchDevelopabilityEdges[IndexPatch],
                                                  DData.PerPatchBendingConstr[IndexPatch], SType);
                                              
        //WriteOBJ("test_ref.obj",DData.PerPatchRefinedPos3D[IndexPatch],DData.PerPatchRefinedFaces[IndexPatch]);
    }

    void GetAnchorPos(const Geo::PatchManaging<ScalarType> &PatchM,
                      std::vector<Geo::Point3<ScalarType>> &AnchorPos)
    {
        PatchM.GetAllSidePos(AnchorPos);
    }

    void GetFixedPos(const Geo::PatchManaging<ScalarType> &PatchM,
                     std::vector<Geo::Point3<ScalarType>> &ToFixPos)
    {
        // std::vector<Geo::Point3<ScalarType> > CornerPos;
        PatchM.GetAllCornerPos(ToFixPos);
        /*std::vector<Geo::Point3<ScalarType> > SidePos;
        PatchM.GetAllSidePos(SidePos);
        ToFixPos=CornerPos;
        ToFixPos.insert(ToFixPos.end(),SidePos.begin(),SidePos.end());*/

        //        std::vector<Geo::Point3<ScalarType >> CornerPos;
        //        PatchM.GetAllCornerPos(CornerPos);
        //        std::set<Geo::Point3<ScalarType> > CornerSet(CornerPos.begin(),CornerPos.end());

        //        std::vector<Geo::Point3<ScalarType > > TestSolvedPos3D=SolvedPos3D;
        //        std::vector<std::vector<int> > TestSolvedFaces=Faces;
        //        RemoveDuplicatedVert(TestSolvedPos3D,TestSolvedFaces);
        //        //WriteOBJ(std::string("test0.obj"),TestSolvedPos3D,TestSolvedFaces);
        //        std::vector<size_t> BorderV;
        //        std::vector<std::vector<int> > NextF;
        //        std::vector<std::vector<int> > NextE;
        //        Geo::getFFAdjacency(TestSolvedFaces,NextF,NextE);
        //        Geo::getBorderVert(TestSolvedFaces,NextF,BorderV);

        //        if (writeDebug)
        //            std::cout<<"All Borders 1:"<<BorderV.size()<<std::endl;

        //        ToFixPos.clear();
        //        for (size_t i=0;i<BorderV.size();i++)
        //        {
        //            Geo::Point3<ScalarType> CurrP=TestSolvedPos3D[BorderV[i]];
        //            if (CornerSet.count(CurrP)>0)ToFixPos.push_back(CurrP);
        //        }
        //        if (writeDebug)
        //            std::cout<<"Need Fixing:"<<ToFixPos.size()<<std::endl;
    }

    //    void GetAssembledRefinedMesh(std::vector<Geo::Point3<ScalarType> > RefinedSolvedPos3D,
    //                                 std::vector<std::vector<int> > RefinedFaces;)
    //    {

    //    }

    // refined vertices of the region that are also vertices of patches outside
    // the region: constrained to their last solved position
    void GetRegionInterfaceConstraints(const Geo::PatchManaging<ScalarType> &PatchM,
                                       const std::vector<bool> &InRegion,
                                       const std::vector<Geo::Point3<ScalarType>> &RegionTarget,
                                       std::vector<int> &BoundIdx,
                                       std::vector<Geo::Point3<ScalarType>> &BoundPos)
    {
        BoundIdx.clear();
        BoundPos.clear();
        // original vertices used by patches outside the region
        std::vector<bool> OutsideV(PatchM.VertPos.size(), false);
        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            if (PatchM.isEmpty(i) || InRegion[i])
                continue;
            for (size_t j = 0; j < PatchM.PData.SubPatchVertToOriginal[i].size(); j++)
                OutsideV[PatchM.PData.SubPatchVertToOriginal[i][j]] = true;
        }
        // their positions in the region patches (the ones of the refined mesh)
        std::set<Geo::Point3<ScalarType>> InterfacePos;
        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            if (PatchM.isEmpty(i) || (!InRegion[i]))
                continue;
            for (size_t j = 0; j < PatchM.PData.SubPatchVertToOriginal[i].size(); j++)
                if (OutsideV[PatchM.PData.SubPatchVertToOriginal[i][j]])
                    InterfacePos.insert(PatchM.PData.SubPatchVertPos[i][j]);
        }

        for (size_t i = 0; i < RegionTarget.size(); i++)
        {
            if (InterfacePos.count(RegionTarget[i]) == 0)
                continue;
            if (DData.RefinedTargetToSolved.count(RegionTarget[i]) == 0)
                continue;
            BoundIdx.push_back(i);
            BoundPos.push_back(DData.RefinedTargetToSolved[RegionTarget[i]]);
        }
    }

    // bool UpdateGlobalData(const Geo::PatchManaging<ScalarType> &PatchM) override
    // {
    // the body of the old UpdateGlobalData is now UpdateGlobalDataOnPatches:
    // with RegionPatches==nullptr it is exactly the old global update,
    // otherwise only the refined mesh of the region is solved (on local copies
    // of the refined data), the vertices shared with the rest of the mesh are
    // constrained to their last solved position, the rest keeps the old solution
    bool UpdateGlobalData(const Geo::PatchManaging<ScalarType> &PatchM) override
    {
        // return UpdateGlobalDataOnPatches(PatchM, nullptr);
        std::vector<int> Changed = PatchM.GetLastUpdatedPatches();
        // global update: required by the setup, final optimization, nothing
        // changed or no previous solution to keep
        if ((GlobalRings < 0) || final_smooth || (Changed.size() == 0) ||
            (DData.RefinedTargetToSolved.size() == 0))
            return UpdateGlobalDataOnPatches(PatchM, nullptr);

        // the changed patches plus GlobalRings rings of neighbours
        std::vector<int> RegionPatches;
        PatchM.GetNeighbourPatches(Changed, RegionPatches);
        for (int r = 1; r < GlobalRings; r++)
        {
            std::vector<int> Grown = RegionPatches;
            PatchM.GetNeighbourPatches(RegionPatches, Grown);
            RegionPatches = Grown;
        }
        if (GlobalRings == 0)
        {
            RegionPatches.clear();
            for (size_t i = 0; i < Changed.size(); i++)
                if (!PatchM.isEmpty(Changed[i]))
                    RegionPatches.push_back(Changed[i]);
        }
        return UpdateGlobalDataOnPatches(PatchM, &RegionPatches);
    }

    bool UpdateGlobalDataOnPatches(const Geo::PatchManaging<ScalarType> &PatchM,
                                   const std::vector<int> *RegionPatches)
    {
        const bool local = (RegionPatches != nullptr);
        std::vector<bool> InRegion;
        if (local)
        {
            InRegion.resize(PatchM.NumPatches(), false);
            for (size_t i = 0; i < RegionPatches->size(); i++)
                InRegion[(*RegionPatches)[i]] = true;
        }
        // in local mode work on copies, the global refined data are kept
        std::vector<Geo::Point3<ScalarType>> LocTarget, LocSolved;
        std::vector<std::vector<int>> LocFaces;
        std::vector<std::pair<int, int>> LocDevEdges;
        std::vector<BendingConstrType> LocBending;
        std::vector<Geo::Point3<ScalarType>> &RefTarget = local ? LocTarget : DData.RefinedTargetPos3D;
        std::vector<Geo::Point3<ScalarType>> &RefSolved = local ? LocSolved : DData.RefinedSolvedPos3D;
        std::vector<std::vector<int>> &RefFaces = local ? LocFaces : DData.RefinedFaces;
        std::vector<std::pair<int, int>> &SolvDevEdges = local ? LocDevEdges : DData.SolvedDevelopabilityEdges;
        std::vector<BendingConstrType> &SolvBending = local ? LocBending : DData.SolvedBendingConstr;

        // UpdateAllPatches(PatchM);

        if (writeDebug)
            std::cout << "UPDATING GLOBAL DATA" << std::endl;

        // assert(PatchM.NumPatches()==PerPatchUVs.size());
        assert(PatchM.NumPatches() == DData.PerPatchDevelopabilityEdges.size());
        assert(PatchM.NumPatches() == DData.PerPatchHasParam.size());
        assert(PatchM.NumPatches() == DData.PerPatchRefinedPos3D.size());
        assert(PatchM.NumPatches() == DData.PerPatchRefinedUVs.size());
        assert(PatchM.NumPatches() == DData.PerPatchRefinedFaces.size());

        PatchM.ComposeMeshFromPatches(SolvedPos3D, Faces);

        // SolvedToOriginal.clear();
        //  std::map<Geo::Point3<ScalarType>,int> VertIdx;
        //  for (size_t i=0;i<VertPos.size();i++)
        //      VertIdx[VertPos[i]]=i;
        //  for (size_t i=0;i<SolvedPos3D.size();i++)
        //  {
        //      assert(VertIdx.count(SolvedPos3D[i])>0);
        //      int IndexV=VertIdx[SolvedPos3D[i]];
        //      SolvedToOriginal.push_back(IndexV);
        //  }

        RefTarget.clear();
        RefSolved.clear();
        RefFaces.clear();

        bool HasParam = true;

        if (writeDebug)
            std::cout << "appending mesh" << std::endl;

        int YesParam = 0;
        int NotParam = 0;

        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            // std::cout<<"Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            if (PatchM.isEmpty(i))
                continue;
            if (local && (!InRegion[i]))
                continue;

            // final optimization: a patch that cannot be parametrized (e.g. a
            // tiny patch with degenerate triangles) made the whole solve fail,
            // so no ruled surface at all; it is kept as it is, without
            // rulings and developability constraints, and the rest is solved
            if (final_smooth && keep_unparam_patches && (!DData.PerPatchHasParam[i]))
            {
                std::cout << "WARNING: patch " << i << " (" << PatchM.PData.SubPatchFaces[i].size()
                          << " faces) cannot be parametrized, kept without rulings" << std::endl;
                DData.PerPatchRefinedPos3D[i] = PatchM.PData.SubPatchVertPos[i];
                DData.PerPatchRefinedFaces[i] = PatchM.PData.SubPatchFaces[i];
                DData.PerPatchRefinedUVs[i] = std::vector<Geo::Point2<ScalarType>>(
                    PatchM.PData.SubPatchVertPos[i].size(), Geo::Point2<ScalarType>(0, 0));
                DData.PerPatchDevelopabilityEdges[i].clear();
                DData.PerPatchBendingConstr[i].clear();
                DData.PerPatchHasParam[i] = true;
            }

            HasParam &= DData.PerPatchHasParam[i];
            if (DData.PerPatchHasParam[i])
                YesParam++;
            else
                NotParam++;

            AppendMesh(RefTarget,
                       RefFaces,
                       DData.PerPatchRefinedPos3D[i],
                       DData.PerPatchRefinedFaces[i]);
        }

        RefSolved = RefTarget;

        // then check if can solve
        if (writeDebug)
        {
            std::cout << "Yes Param:" << YesParam << std::endl;
            std::cout << "No Param:" << NotParam << std::endl;

            std::cout << "current allocated Size " << DData.PerPatchHasParam.size() << std::endl;

            std::cout << "--------" << std::endl;
            for (size_t i = 0; i < DData.PerPatchHasParam.size(); i++)
            {
                if (PatchM.isEmpty(i))
                    continue;
                std::cout << "*** G-Has Param  " << DData.PerPatchHasParam[i] << " Empty " << PatchM.isEmpty(i) << std::endl;
            }
        }

        // distances before this update, to find the patches that this update
        // made exceed the max error (see OthersOk)
        std::vector<ScalarType> OldFaceDistances = DData.SolvedFaceDistances;
        DData.OthersOk = true;

        DData.SolvedVertDistances.clear();
        DData.SolvedFaceDistances.clear();
        DData.SolvedVertDistances.resize(SolvedPos3D.size(), MaxErr);
        DData.SolvedFaceDistances.resize(Faces.size(), MaxErr);

        if (!HasParam)
            return false;

        if (writeDebug)
            std::cout << "mapping developability constraints" << std::endl;

        if (make_border_consistent)
        {
            // std::cout<<"MAKE CONSISTENT"<<std::endl;
            // WriteOBJ("test.obj",RefTarget,RefFaces);
            DevelopablePatch<ScalarType>::MakeConsistentAlongEdges(RefTarget, RefFaces);
            RefSolved = RefTarget;
            // std::cout<<"MODE WITH CONSISTENT"<<std::endl;
        }

        // then map the developabilty constraints
        std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> DevelConstrPos;
        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            if (local && (!InRegion[i]))
                continue;
            for (size_t j = 0; j < DData.PerPatchDevelopabilityEdges[i].size(); j++)
            {
                int VIdx0 = DData.PerPatchDevelopabilityEdges[i][j].first;
                int VIdx1 = DData.PerPatchDevelopabilityEdges[i][j].second;
                assert(VIdx0 >= 0);
                assert(VIdx1 >= 0);
                assert(VIdx0 < (int)DData.PerPatchRefinedPos3D[i].size());
                assert(VIdx1 < (int)DData.PerPatchRefinedPos3D[i].size());
                Geo::Point3<ScalarType> Pos0 = DData.PerPatchRefinedPos3D[i][VIdx0];
                Geo::Point3<ScalarType> Pos1 = DData.PerPatchRefinedPos3D[i][VIdx1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
                DevelConstrPos.insert(KeyE);
            }
        }

        SolvDevEdges.clear();

        if (writeDebug)
            std::cout << "re-adding constraints in global mesh" << std::endl;

        // then re-add the edges on the complete mesh
        for (size_t i = 0; i < RefFaces.size(); i++)
        {
            assert(RefFaces[i].size() == 3);
            for (size_t j = 0; j < 3; j++)
            {
                int VIdx0 = RefFaces[i][j];
                int VIdx1 = RefFaces[i][(j + 1) % 3];
                assert(VIdx0 >= 0);
                assert(VIdx1 >= 0);
                assert(VIdx0 < (int)RefTarget.size());
                assert(VIdx1 < (int)RefTarget.size());
                Geo::Point3<ScalarType> Pos0 = RefTarget[VIdx0];
                Geo::Point3<ScalarType> Pos1 = RefTarget[VIdx1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
                if (DevelConstrPos.count(KeyE) == 0)
                    continue;
                SolvDevEdges.push_back(std::pair<int, int>(std::min(VIdx0, VIdx1), std::max(VIdx0, VIdx1)));
            }
        }
        std::sort(SolvDevEdges.begin(), SolvDevEdges.end());
        auto last = std::unique(SolvDevEdges.begin(), SolvDevEdges.end());
        SolvDevEdges.erase(last, SolvDevEdges.end());

        int CurrV = 0;
        SolvBending.clear();
        for (size_t c = 0; c < DData.PerPatchBendingConstr.size(); c++)
        {
            if (PatchM.isEmpty(c))
                continue;
            if (local && (!InRegion[c]))
                continue;
            for (size_t i = 0; i < DData.PerPatchBendingConstr[c].size(); i++)
            {
                BendingConstrType NewConstr = DData.PerPatchBendingConstr[c][i];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> PosE[3];
                NewConstr.E[0].first += CurrV;
                NewConstr.E[0].second += CurrV;
                NewConstr.E[1].first += CurrV;
                NewConstr.E[1].second += CurrV;
                NewConstr.E[2].first += CurrV;
                NewConstr.E[2].second += CurrV;
                SolvBending.push_back(NewConstr);
            }
            CurrV += DData.PerPatchRefinedPos3D[c].size();
        }

        if (writeDebug)
            std::cout << "solving" << std::endl;

        // WriteOBJ("Init_Refined.obj",RefTarget,RefFaces);

        // initialize solver
        DevelopableApproximation<ScalarType> DevApprox(RefTarget,
                                                       RefSolved,
                                                       RefFaces,
                                                       SolvDevEdges,
                                                       SolvBending);

        // get the ones to be fixed
        std::vector<Geo::Point3<ScalarType>> ToFixPos;
        GetFixedPos(PatchM, ToFixPos);

        std::vector<Geo::Point3<ScalarType>> AnchorPos;
        GetAnchorPos(PatchM, AnchorPos);

        // ScalarType OldBorderSM=DevApprox.WeightBorderSmooth;
        // ScalarType OldBendingWeight=DevApprox.BendingSmoothWeight;//BendingWeight;
        // bool OldAdaptiveBend=DevApprox.AdaptiveBend;

        if (final_smooth)
        {
            DevApprox.WeightBorderSmooth = final_smooth_BorderSmooth; // 0.5;
            // DevApprox.BendingWeight=final_smooth_BendingWeight;//2;
            DevApprox.BendingSmoothWeight = final_smooth_BendingWeight; // 2;
            DevApprox.WeightSideAnchor = final_smoot_AnchorPointsWeight;
            // DevApprox.Bilaplacian=bilaplacian;
            DevApprox.BilaplacianBorder = final_bilaplacian;
            DevApprox.AdaptiveBend = final_AdaptiveBend;
            DevApprox.AdaptiveBendInverse = final_AdaptiveBendInverse;
            DevApprox.WeightCornerProximity = final_corner_proximity;
            DevApprox.BorderSmoothStopAtCorners = final_border_stop_at_corners;
            // DevApprox.DevelWeight=1000000;
        }
        else
        {
            DevApprox.BilaplacianBorder = opt_bilaplacian;
            DevApprox.AdaptiveBend = opt_AdaptiveBend;
            DevApprox.AdaptiveBendInverse = opt_AdaptiveBendInverse;
            DevApprox.WeightBorderSmooth = opt_smooth_BorderSmooth;
            DevApprox.BendingSmoothWeight = opt_smooth_BendingWeight;
            DevApprox.WeightSideAnchor = opt_smoot_AnchorPointsWeight;
        }
        std::vector<int> BoundIdx;
        std::vector<Geo::Point3<ScalarType>> BoundPos;
        if (local)
            GetRegionInterfaceConstraints(PatchM, InRegion, RefTarget, BoundIdx, BoundPos);
        DevApprox.Init(ToFixPos, AnchorPos, BoundIdx, BoundPos);
        // bool isOK=DevApprox.CheckLinearConstr();
        // if (!isOK){std::cout<<"Error LIN CONSTR !!!!"<<std::endl;exit(0);}

        // bool HasNan0=HasNaNVert(RefSolved);
        // if (HasNan0){std::cout<<"Error Nan 0 !!!!"<<std::endl;exit(0);}

        DevApprox.Solve();

        // bool HasNan1=HasNaNVert(RefSolved);
        // if (HasNan1){std::cout<<"Error Nan 1 !!!!"<<std::endl;exit(0);}

        if (final_smooth)
        {
            // DevApprox.BendingWeight=OldBendingWeight;
            //  DevApprox.BendingSmoothWeight=OldBendingWeight;
            //  DevApprox.WeightBorderSmooth=OldBorderSM;
            //  DevApprox.AdaptiveBend=OldAdaptiveBend;
            std::cout << "Smoothing all" << std::endl;
            if (final_reproject)
                DevApprox.FinalReproject();
        }

        if (writeDebug)
            std::cout << "remapping back" << std::endl;

        // then map back to the unrefined mesh
        std::map<Geo::Point3<ScalarType>, int> PosToIDX;
        for (size_t i = 0; i < RefTarget.size(); i++)
            PosToIDX[RefTarget[i]] = i;

        // save old positions
        // std::vector<Geo::Point3<ScalarType> > TargetPos=SolvedPos3D;
        TargetPos3D = SolvedPos3D;
        std::vector<std::pair<int, int>> BorderE;
        Geo::getBorderEdges(Faces, BorderE);
        TargetFeatures3D.clear();
        for (size_t i = 0; i < BorderE.size(); i++)
        {
            int IndexV0 = BorderE[i].first;
            int IndexV1 = BorderE[i].second;
            Geo::Point3<ScalarType> P0 = TargetPos3D[IndexV0];
            Geo::Point3<ScalarType> P1 = TargetPos3D[IndexV1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> Key(std::min(P0, P1), std::max(P0, P1));
            TargetFeatures3D.insert(Key);
        }
        // std::cout<<"Teste:"<<TargetFeatures3D.size()<<std::endl;
        // update to new one
        // for (size_t i = 0; i < SolvedPos3D.size(); i++)
        // {
        //     assert(PosToIDX.count(SolvedPos3D[i]) > 0);
        //     int IndexRef = PosToIDX[SolvedPos3D[i]];
        //     assert(IndexRef >= 0);
        //     assert(IndexRef < RefSolved.size());
        //     SolvedPos3D[i] = RefSolved[IndexRef];
        // }
        for (size_t i = 0; i < SolvedPos3D.size(); i++)
        {
            if (local && (PosToIDX.count(SolvedPos3D[i]) == 0))
            {
                // outside the region: keep the last solution
                if (DData.RefinedTargetToSolved.count(SolvedPos3D[i]) > 0)
                    SolvedPos3D[i] = DData.RefinedTargetToSolved[SolvedPos3D[i]];
                continue;
            }
            assert(PosToIDX.count(SolvedPos3D[i]) > 0);
            int IndexRef = PosToIDX[SolvedPos3D[i]];
            assert(IndexRef >= 0);
            assert(IndexRef < RefSolved.size());
            SolvedPos3D[i] = RefSolved[IndexRef];
        }

        // remember the solution (all of it after a global update)
        if (!local)
            DData.RefinedTargetToSolved.clear();
        for (size_t i = 0; i < RefTarget.size(); i++)
            DData.RefinedTargetToSolved[RefTarget[i]] = RefSolved[i];
        if (writeDebug)
            std::cout << "update distances" << std::endl;

        // SolvedVertDistances.clear();
        for (size_t i = 0; i < SolvedPos3D.size(); i++)
            DData.SolvedVertDistances[i] = (SolvedPos3D[i] - TargetPos3D[i]).Norm();

        // SolvedFaceDistances.clear();
        for (size_t i = 0; i < Faces.size(); i++)
        {
            ScalarType Avg = 0;
            int IndexV0 = Faces[i][0];
            int IndexV1 = Faces[i][1];
            int IndexV2 = Faces[i][2];
            assert(IndexV0 < DData.SolvedVertDistances.size());
            assert(IndexV1 < DData.SolvedVertDistances.size());
            assert(IndexV2 < DData.SolvedVertDistances.size());
            Avg += DData.SolvedVertDistances[IndexV0];
            Avg += DData.SolvedVertDistances[IndexV1];
            Avg += DData.SolvedVertDistances[IndexV2];
            Avg /= 3;
            DData.SolvedFaceDistances[i] = Avg;
        }

        // the global conditions are checked on the same region of the update
        // (all the patches for a global update): a patch of the region, other
        // than the changed ones, that was below the max error and now exceeds
        // it makes the change not acceptable (see IsCorrectAfterGlobalData)
        if (OldFaceDistances.size() == DData.SolvedFaceDistances.size())
        {
            std::vector<int> Changed = PatchM.GetLastUpdatedPatches();
            std::set<int> ChangedSet(Changed.begin(), Changed.end());
            for (size_t i = 0; (i < PatchM.NumPatches()) && DData.OthersOk; i++)
            {
                if (PatchM.isEmpty(i) || (ChangedSet.count(i) > 0))
                    continue;
                if (local && (!InRegion[i]))
                    continue;
                const std::vector<int> &PFaces = PatchM.PData.PatchOriginalFaces[i];
                for (size_t j = 0; j < PFaces.size(); j++)
                {
                    int IndexF = PFaces[j];
                    if ((OldFaceDistances[IndexF] <= MaxErr) &&
                        (DData.SolvedFaceDistances[IndexF] > MaxErr))
                    {
                        DData.OthersOk = false;
                        break;
                    }
                }
            }
        }

        if (writeDebug)
            std::cout << "DONE" << std::endl;

        // WriteOBJ("Final_OPT.obj",SolvedPos3D,Faces);
        return true;
    }


    bool UpdateGlobalData_2() 
    {
        
        //PatchM.ComposeMeshFromPatches(SolvedPos3D, Faces);

        DData.RefinedTargetPos3D.clear();
        DData.RefinedSolvedPos3D.clear();
        DData.RefinedFaces.clear();

        bool HasParam = true;

        if (writeDebug)
            std::cout << "appending mesh" << std::endl;

        int YesParam = 0;
        int NotParam = 0;

        for (size_t i = 0; i < DData.PerPatchRefinedPos3D.size(); i++)
        {
            // std::cout<<"Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            // if (PatchM.isEmpty(i))
            //     continue;

            // HasParam &= DData.PerPatchHasParam[i];
            // if (DData.PerPatchHasParam[i])
            //     YesParam++;
            // else
            //     NotParam++;

            AppendMesh(DData.RefinedTargetPos3D,
                       DData.RefinedFaces,
                       DData.PerPatchRefinedPos3D[i],
                       DData.PerPatchRefinedFaces[i]);
        }

        DData.RefinedSolvedPos3D = DData.RefinedTargetPos3D;

        // DData.SolvedVertDistances.clear();
        // DData.SolvedFaceDistances.clear();
        // DData.SolvedVertDistances.resize(SolvedPos3D.size(), MaxErr);
        // DData.SolvedFaceDistances.resize(Faces.size(), MaxErr);

        // if (!HasParam)
        //     return false;

        // if (writeDebug)
        //     std::cout << "mapping developability constraints" << std::endl;

        if (make_border_consistent)
        {
            // std::cout<<"MAKE CONSISTENT"<<std::endl;
            // WriteOBJ("test.obj",DData.RefinedTargetPos3D,DData.RefinedFaces);
            DevelopablePatch<ScalarType>::MakeConsistentAlongEdges(DData.RefinedTargetPos3D, DData.RefinedFaces);
            //WriteOBJ("test.obj",DData.RefinedTargetPos3D,DData.RefinedFaces);
            DData.RefinedSolvedPos3D = DData.RefinedTargetPos3D;
            // std::cout<<"MODE WITH CONSISTENT"<<std::endl;
        }

        // then map the developabilty constraints
        std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> DevelConstrPos;
        for (size_t i = 0; i <  DData.PerPatchDevelopabilityEdges.size(); i++)
        {
            for (size_t j = 0; j < DData.PerPatchDevelopabilityEdges[i].size(); j++)
            {
                int VIdx0 = DData.PerPatchDevelopabilityEdges[i][j].first;
                int VIdx1 = DData.PerPatchDevelopabilityEdges[i][j].second;
                assert(VIdx0 >= 0);
                assert(VIdx1 >= 0);
                assert(VIdx0 < (int)DData.PerPatchRefinedPos3D[i].size());
                assert(VIdx1 < (int)DData.PerPatchRefinedPos3D[i].size());
                Geo::Point3<ScalarType> Pos0 = DData.PerPatchRefinedPos3D[i][VIdx0];
                Geo::Point3<ScalarType> Pos1 = DData.PerPatchRefinedPos3D[i][VIdx1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
                DevelConstrPos.insert(KeyE);
            }
        }

        DData.SolvedDevelopabilityEdges.clear();

        if (writeDebug)
            std::cout << "re-adding constraints in global mesh" << std::endl;

        // then re-add the edges on the complete mesh
        for (size_t i = 0; i < DData.RefinedFaces.size(); i++)
        {
            assert(DData.RefinedFaces[i].size() == 3);
            for (size_t j = 0; j < 3; j++)
            {
                int VIdx0 = DData.RefinedFaces[i][j];
                int VIdx1 = DData.RefinedFaces[i][(j + 1) % 3];
                assert(VIdx0 >= 0);
                assert(VIdx1 >= 0);
                assert(VIdx0 < (int)DData.RefinedTargetPos3D.size());
                assert(VIdx1 < (int)DData.RefinedTargetPos3D.size());
                Geo::Point3<ScalarType> Pos0 = DData.RefinedTargetPos3D[VIdx0];
                Geo::Point3<ScalarType> Pos1 = DData.RefinedTargetPos3D[VIdx1];
                std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> KeyE(std::min(Pos0, Pos1), std::max(Pos0, Pos1));
                if (DevelConstrPos.count(KeyE) == 0)
                    continue;
                DData.SolvedDevelopabilityEdges.push_back(std::pair<int, int>(std::min(VIdx0, VIdx1), std::max(VIdx0, VIdx1)));
            }
        }
        std::sort(DData.SolvedDevelopabilityEdges.begin(), DData.SolvedDevelopabilityEdges.end());
        auto last = std::unique(DData.SolvedDevelopabilityEdges.begin(), DData.SolvedDevelopabilityEdges.end());
        DData.SolvedDevelopabilityEdges.erase(last, DData.SolvedDevelopabilityEdges.end());

        int CurrV = 0;
        DData.SolvedBendingConstr.clear();
        for (size_t c = 0; c < DData.PerPatchBendingConstr.size(); c++)
        {
            // if (PatchM.isEmpty(c))
            //     continue;
            for (size_t i = 0; i < DData.PerPatchBendingConstr[c].size(); i++)
            {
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

        if (writeDebug)
            std::cout << "solving" << std::endl;

        // WriteOBJ("Init_Refined.obj",DData.RefinedTargetPos3D,DData.RefinedFaces);

        // initialize solver
        DevelopableApproximation<ScalarType> DevApprox(DData.RefinedTargetPos3D,
                                                       DData.RefinedSolvedPos3D,
                                                       DData.RefinedFaces,
                                                       DData.SolvedDevelopabilityEdges,
                                                       DData.SolvedBendingConstr);

        // get the ones to be fixed
        std::vector<Geo::Point3<ScalarType>> ToFixPos;
        //GetFixedPos(PatchM, ToFixPos);

        std::vector<Geo::Point3<ScalarType>> AnchorPos;
        //GetAnchorPos(PatchM, AnchorPos);

        // ScalarType OldBorderSM=DevApprox.WeightBorderSmooth;
        // ScalarType OldBendingWeight=DevApprox.BendingSmoothWeight;//BendingWeight;
        // bool OldAdaptiveBend=DevApprox.AdaptiveBend;

        if (final_smooth)
        {
            DevApprox.WeightBorderSmooth = final_smooth_BorderSmooth; // 0.5;
            // DevApprox.BendingWeight=final_smooth_BendingWeight;//2;
            DevApprox.BendingSmoothWeight = final_smooth_BendingWeight; // 2;
            DevApprox.WeightSideAnchor = final_smoot_AnchorPointsWeight;
            // DevApprox.Bilaplacian=bilaplacian;
            DevApprox.BilaplacianBorder = final_bilaplacian;
            DevApprox.AdaptiveBend = final_AdaptiveBend;
            DevApprox.AdaptiveBendInverse = final_AdaptiveBendInverse;
            DevApprox.WeightCornerProximity = final_corner_proximity;
            DevApprox.BorderSmoothStopAtCorners = final_border_stop_at_corners;
            // DevApprox.DevelWeight=1000000;
        }
        else
        {
            DevApprox.BilaplacianBorder = opt_bilaplacian;
            DevApprox.AdaptiveBend = opt_AdaptiveBend;
            DevApprox.AdaptiveBendInverse = opt_AdaptiveBendInverse;
            DevApprox.WeightBorderSmooth = opt_smooth_BorderSmooth;
            DevApprox.BendingSmoothWeight = opt_smooth_BendingWeight;
            DevApprox.WeightSideAnchor = opt_smoot_AnchorPointsWeight;
        }
        std::vector<int> BoundIdx;
        std::vector<Geo::Point3<ScalarType>> BoundPos;
        DevApprox.Init(ToFixPos, AnchorPos, BoundIdx, BoundPos);
        bool isOK=DevApprox.CheckLinearConstr();
        if (!isOK){std::cout<<"Error LIN CONSTR !!!!"<<std::endl;exit(0);}

        // bool HasNan0=HasNaNVert(DData.RefinedSolvedPos3D);
        // if (HasNan0){std::cout<<"Error Nan 0 !!!!"<<std::endl;exit(0);}

        std::cout<<"SOLVING"<<std::endl;
        DevApprox.Solve();
        std::cout<<"Solved"<<std::endl;

        // bool HasNan1=HasNaNVert(DData.RefinedSolvedPos3D);
        // if (HasNan1){std::cout<<"Error Nan 1 !!!!"<<std::endl;exit(0);}

        if (final_smooth)
        {
            // DevApprox.BendingWeight=OldBendingWeight;
            //  DevApprox.BendingSmoothWeight=OldBendingWeight;
            //  DevApprox.WeightBorderSmooth=OldBorderSM;
            //  DevApprox.AdaptiveBend=OldAdaptiveBend;
            std::cout << "Smoothing all" << std::endl;
            if (final_reproject)
                DevApprox.FinalReproject();
        }

        if (writeDebug)
            std::cout << "remapping back" << std::endl;
        
       // std::cout<<"Post 0 "<<std::endl;
        // then map back to the unrefined mesh
        std::map<Geo::Point3<ScalarType>, int> PosToIDX;
        for (size_t i = 0; i < DData.RefinedTargetPos3D.size(); i++)
            PosToIDX[DData.RefinedTargetPos3D[i]] = i;

        //std::cout<<"Post 1 "<<std::endl;
        // save old positions
        // std::vector<Geo::Point3<ScalarType> > TargetPos=SolvedPos3D;
        TargetPos3D = SolvedPos3D;
        std::vector<std::pair<int, int>> BorderE;
        Geo::getBorderEdges(Faces, BorderE);
        TargetFeatures3D.clear();
        for (size_t i = 0; i < BorderE.size(); i++)
        {
            int IndexV0 = BorderE[i].first;
            int IndexV1 = BorderE[i].second;
            Geo::Point3<ScalarType> P0 = TargetPos3D[IndexV0];
            Geo::Point3<ScalarType> P1 = TargetPos3D[IndexV1];
            std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>> Key(std::min(P0, P1), std::max(P0, P1));
            TargetFeatures3D.insert(Key);
        }
        //std::cout<<"Post 2 "<<std::endl;
        // std::cout<<"Teste:"<<TargetFeatures3D.size()<<std::endl;
        // update to new one
        for (size_t i = 0; i < SolvedPos3D.size(); i++)
        {
            assert(PosToIDX.count(SolvedPos3D[i]) > 0);
            int IndexRef = PosToIDX[SolvedPos3D[i]];
            assert(IndexRef >= 0);
            assert(IndexRef < DData.RefinedSolvedPos3D.size());
            SolvedPos3D[i] = DData.RefinedSolvedPos3D[IndexRef];
        }
        if (writeDebug)
            std::cout << "update distances" << std::endl;
        
        //std::cout<<"Post 2.1 "<<std::endl;
        // SolvedVertDistances.clear();
        // for (size_t i = 0; i < SolvedPos3D.size(); i++)
        //     DData.SolvedVertDistances[i] = (SolvedPos3D[i] - TargetPos3D[i]).Norm();
        
        // std::cout<<"Post 2.2 "<<std::endl;

        // // SolvedFaceDistances.clear();
        // for (size_t i = 0; i < Faces.size(); i++)
        // {
        //     ScalarType Avg = 0;
        //     int IndexV0 = Faces[i][0];
        //     int IndexV1 = Faces[i][1];
        //     int IndexV2 = Faces[i][2];
        //     assert(IndexV0 < DData.SolvedVertDistances.size());
        //     assert(IndexV1 < DData.SolvedVertDistances.size());
        //     assert(IndexV2 < DData.SolvedVertDistances.size());
        //     Avg += DData.SolvedVertDistances[IndexV0];
        //     Avg += DData.SolvedVertDistances[IndexV1];
        //     Avg += DData.SolvedVertDistances[IndexV2];
        //     Avg /= 3;
        //     DData.SolvedFaceDistances[i] = Avg;
        // }
        // std::cout<<"Post 3 "<<std::endl;
        if (writeDebug)
            std::cout << "DONE" << std::endl;

        // WriteOBJ("Final_OPT.obj",SolvedPos3D,Faces);
        return true;
    }
    
    void UpdateAllPatches(const Geo::PatchManaging<ScalarType> &PatchM)
    {
        DData.PerPatchHasParam.clear();
        DData.PerPatchRefinedPos3D.clear();
        DData.PerPatchRefinedUVs.clear();
        DData.PerPatchRefinedFaces.clear();
        DData.PerPatchDevelopabilityEdges.clear();
        DData.PerPatchBendingConstr.clear();

        DData.SolvedVertDistances.clear();
        DData.SolvedFaceDistances.clear();

        DData.SolvedDevelopabilityEdges.clear();
        DData.RefinedTargetPos3D.clear();
        DData.RefinedSolvedPos3D.clear();
        DData.RefinedFaces.clear();

        SolvedPos3D.clear();
        Faces.clear();

        // saveDbg=true;
        for (size_t i = 0; i < PatchM.NumPatches(); i++)
        {
            if (PatchM.isEmpty(i))
                continue;

            // std::string testUV = "TestPatch_" + std::to_string(i) + ".obj";
            // WriteOBJ(testUV, PatchM.PData.SubPatchVertPos[i], PatchM.PData.SubPatchFaces[i]);
            //saveDbg=true;
            UpdatePatchData(PatchM, i);
        //     DData.PerPatchRefinedPos3D[IndexPatch] = PatchM.PData.SubPatchVertPos[IndexPatch];
        // DData.PerPatchRefinedUVs[IndexPatch] = UVPatch;
        // DData.PerPatchRefinedFaces[IndexPatch] 
           
        //    exit(0);
        }
        // saveDbg=false;
    }

    void UpdateAllPatchesFromFaceIdx(const std::vector<std::vector<int> > &PatchFaces,
                                     const std::set<Geo::Point3<ScalarType> > &CornerPos)
    {
        DData.PerPatchHasParam.clear();
        DData.PerPatchRefinedPos3D.clear();
        DData.PerPatchRefinedUVs.clear();
        DData.PerPatchRefinedFaces.clear();
        DData.PerPatchDevelopabilityEdges.clear();
        DData.PerPatchBendingConstr.clear();

        DData.SolvedVertDistances.clear();
        DData.SolvedFaceDistances.clear();

        DData.SolvedDevelopabilityEdges.clear();
        DData.RefinedTargetPos3D.clear();
        DData.RefinedSolvedPos3D.clear();
        DData.RefinedFaces.clear();

        // SolvedPos3D.clear();
        // Faces.clear();

       // WriteOBJ("testSolved.obj",SolvedPos3D,Faces);

        // saveDbg=true;
        for (size_t i = 0; i < PatchFaces.size(); i++)
        {
            if (PatchFaces[i].empty())
                continue;
            
            std::vector<Geo::Point3<ScalarType>> SubmeshPos;
            std::vector<std::vector<int> > SubmeshFaces;
            std::vector<int> OriginalVert,OriginalElem;

            CopySubMesh<ScalarType>(SolvedPos3D,Faces,PatchFaces[i],SubmeshPos,SubmeshFaces,OriginalVert,OriginalElem);
            //then get the corners
            std::vector<int> PatchCorners;
            for (size_t j=0;j<SubmeshPos.size();j++)
            {
                if (CornerPos.count(SubmeshPos[j])>0)
                PatchCorners.push_back(j);
            }
            UpdatePatchDataFromSubMesh(SubmeshPos,SubmeshFaces,PatchCorners,i);
            //UpdatePatchData(PatchM, i);
        }
        // saveDbg=false;
    }

    virtual void GetPerFaceScalar(const Geo::PatchManaging<ScalarType> &PatchM,
                                  const int &IndexPatch,
                                  std::vector<ScalarType> &FaceV) const override
    {
        assert(IndexPatch < PatchM.NumPatches());
        assert(IndexPatch < PatchM.PData.SubPatchFacesToOriginal.size());
        for (size_t i = 0; i < PatchM.PData.SubPatchFacesToOriginal[IndexPatch].size(); i++)
        {
            int IndexF = PatchM.PData.SubPatchFacesToOriginal[IndexPatch][i];
            assert(IndexF >= 0);
            assert(IndexF < DData.SolvedFaceDistances.size());
            FaceV.push_back(DData.SolvedFaceDistances[IndexF]);
        }
    }

    bool IsCorrect(const Geo::PatchManaging<ScalarType> &PatchM,
                   const int &IndexPatch) const override
    {
        assert(MaxErr > 0);
        assert(IndexPatch >= 0);
        assert(IndexPatch < PatchM.NumPatches());

        // can't be parametrized in that case
        // std::cout<<"test UV"<<std::endl;

        if (!PatchM.isDiskLike(IndexPatch))
            return false;

        if (PatchM.NumBorders(IndexPatch) != 1)
            return false;

        // this is for the first patch
        if (DData.PerPatchHasParam.size() == 0)
            return false;

        if (!DData.PerPatchHasParam[IndexPatch])
            return false;

        //        if (SolvedFaceDistances.size()==0)return false;

        //        std::vector<ScalarType> FaceV;
        //        GetPerFaceScalar(PatchM,IndexPatch,FaceV);
        //        for (size_t i=0;i<FaceV.size();i++)
        //              if (FaceV[i]>MaxErr)return false;

        return true;
    }

    bool IsCorrectAfterGlobalData(const Geo::PatchManaging<ScalarType> &PatchM,
                                  const int &IndexPatch) const override
    {
        assert(MaxErr > 0);
        assert(IndexPatch >= 0);
        assert(IndexPatch < PatchM.NumPatches());

        //        //can't be parametrized in that case
        //        //std::cout<<"test UV"<<std::endl;

        //        if (!PatchM.isDiskLike(IndexPatch))return false;

        //        if (PatchM.NumBorders(IndexPatch)!=1)return false;

        //        //this is for the first patch
        //        if (PerPatchHasParam.size()==0)return false;

        //        if (!PerPatchHasParam[IndexPatch])return false;

        if (DData.SolvedFaceDistances.size() == 0)
            return false;

        std::vector<ScalarType> FaceV;
        GetPerFaceScalar(PatchM, IndexPatch, FaceV);
        for (size_t i = 0; i < FaceV.size(); i++)
            if (FaceV[i] > MaxErr)
                return false;

        // a changed patch is correct only if the update did not break the
        // other patches of its region (see GlobalRings, OthersOk)
        if (!DData.OthersOk)
        {
            std::vector<int> Changed = PatchM.GetLastUpdatedPatches();
            if (std::find(Changed.begin(), Changed.end(), IndexPatch) != Changed.end())
                return false;
        }

        return true;
    }

    std::string Name() const override
    {
        return std::string("developability");
    }

    void Init(const ScalarType _MaxErr,
              const ScalarType _RefDevStep)
    // int _MaxSides)
    {
        MaxErr = _MaxErr;
        RefDevStep = _RefDevStep;
        // MaxSides=_MaxSides;
    }

    // void GetRefinedCornerIDX(const Geo::PatchManaging<ScalarType> &PatchM,
    //                          std::vector<int> &CornerIdx)
    // {
    //     CornerIdx.clear();
    //     std::vector<int> CornerIdx;
    //     PatchM.GetAllCorners(CornerP);
    //     std::set<Geo::Point3<ScalarType>> CornerPSet;
    //     CornerPSet.insert(CornerP.begin(), CornerP.end());
    //     for (size_t i = 0; i < DData.RefinedSolvedPos3D.size(); i++)
    //     {
    //         if (CornerPSet.count(DData.RefinedSolvedPos3D[i]) == 0)
    //             continue;
    //         CornerIdx.push_back(i);
    //     }
    //     // std::vector<Geo::Point3<ScalarType>> CornerP;
    //     // PatchM.GetAllCornerPos(CornerP);
    //     // std::set<Geo::Point3<ScalarType>> CornerPSet;
    //     // CornerPSet.insert(CornerP.begin(), CornerP.end());
    //     // for (size_t i = 0; i < DData.RefinedSolvedPos3D.size(); i++)
    //     // {
    //     //     if (CornerPSet.count(DData.RefinedSolvedPos3D[i]) == 0)
    //     //         continue;
    //     //     CornerIdx.push_back(i);
    //     // }
    // }

    void Reallocate()
    {
        // std::cout<<"Max Err "<<MaxErr<<std::endl;
        DData.SolvedVertDistances = std::vector<ScalarType>(SolvedPos3D.size(), MaxErr * 2);
        DData.SolvedFaceDistances = std::vector<ScalarType>(Faces.size(), MaxErr * 2);
    }

    DevelopabilityCondition(std::vector<Geo::Point3<ScalarType>> &_SolvedPos3D,
                            std::vector<Field::CrossF<ScalarType>> &_VertCurv,
                            std::vector<std::vector<int>> &_Faces,
                            std::vector<Field::CrossF<ScalarType>> &_FaceCurv) : SolvedPos3D(_SolvedPos3D),
                                                                                 Faces(_Faces),
                                                                                 VertCurv(_VertCurv),
                                                                                 FaceCurv(_FaceCurv)
    {
        MaxErr = -1;
        RefDevStep = -1;
        DData.SolvedVertDistances = std::vector<ScalarType>(SolvedPos3D.size(), MaxErr * 2);
        DData.SolvedFaceDistances = std::vector<ScalarType>(Faces.size(), MaxErr * 2);
        writeDebug = false;
        final_smooth = false;
        make_border_consistent = true; // false

        opt_bilaplacian = true;
        opt_AdaptiveBend = true;
        // inverted adaptive factor: bending on the anisotropic patches
        opt_AdaptiveBendInverse = true;
        opt_smooth_BorderSmooth = 1;
        // opt_smooth_BendingWeight = 0;
        // (same as the final one; tested: it does not change the decomposition)
        opt_smooth_BendingWeight = 4.0;
        opt_smoot_AnchorPointsWeight = 0;

        // final_smooth_BorderSmooth = 2;
        // (with 2 the border made hooks near the corners and the T-junctions,
        // tested on Yas: 10 removes them, +2% average error)
        final_smooth_BorderSmooth = 10;
        // final_smooth_BendingWeight = 4.0;
        final_smooth_BendingWeight = 10.0;
        final_smoot_AnchorPointsWeight = 0.5;
        final_bilaplacian = true;
        // final_AdaptiveBend = true;
        // final_AdaptiveBendInverse = true;
        // (uniform bending smoothness in the final optimization)
        final_AdaptiveBend = false;
        final_AdaptiveBendInverse = false;

        final_reproject = true;
        saveDbg = false;
        ParamType = Geo::UVUtils<ScalarType>::UVArap;
        // MaxSides=5;
        // finalFlatten=false;
        // SType = STStochastic;
        SType = STBBorderDist;
    }
};

#endif
