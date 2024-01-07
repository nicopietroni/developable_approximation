#ifndef DEVELOPABILITY_DECOMPOSITION_CONDITION
#define DEVELOPABILITY_DECOMPOSITION_CONDITION

#include <vector>
#include <field_graph/patch_managing.h>
#include <field_graph/basic_decomposition_conditions.h>
#include "developable_patch.h"
#include "developable_approximation.h"
#include <UV_param.h>
#include <point2.h>
#include <point3.h>

//#include "UV_distortion.h"
//#include "math_utils.h"

template <class ScalarType>
class DevelopabilityCondition:public Geo::PatchCondition<ScalarType>
{
    //PER PATCH INFO
    std::vector<bool> PerPatchHasParam;

//    std::vector<std::vector<Geo::Point3<ScalarType> > > PerPatchPos3D;
//    std::vector<std::vector<Geo::Point2<ScalarType> > > PerPatchUVs;
//    std::vector<std::vector<std::vector<int> > > PerPatchFaces;

    std::vector<std::vector<Geo::Point3<ScalarType> > > PerPatchRefinedPos3D;
    std::vector<std::vector<Geo::Point2<ScalarType> > > PerPatchRefinedUVs;
    std::vector<std::vector<std::vector<int> > > PerPatchRefinedFaces;
    std::vector<std::vector<std::pair<int,int> > > PerPatchDevelopabilityEdges;

    std::vector<Geo::Point3<ScalarType> > &SolvedPos3D;
    std::vector<std::vector<int> > &Faces;


public:
    std::vector<ScalarType> SolvedVertDistances;
    std::vector<ScalarType> SolvedFaceDistances;

    std::vector<std::pair<int,int> > SolvedDevelopabilityEdges;
    std::vector<Geo::Point3<ScalarType> > RefinedTargetPos3D;
    std::vector<Geo::Point3<ScalarType> > RefinedSolvedPos3D;
    std::vector<std::vector<int> > RefinedFaces;


    ScalarType MaxErr;
    ScalarType RefDevStep;
    //ScalarType Percentile;
    bool writeDebug;

    virtual void UpdatePatchIndex(std::map<int,int> &PatchIdxRemap)override
    {
        //assert(0);
//        assert(PerPatchHasParam.size()==PerPatchPos3D.size());
//        assert(PerPatchHasParam.size()==PerPatchUVs.size());
//        assert(PerPatchHasParam.size()==PerPatchFaces.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedPos3D.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedUVs.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedFaces.size());
        assert(PerPatchHasParam.size()==PerPatchDevelopabilityEdges.size());


        std::vector<bool> New_PerPatchHasParam;
//        std::vector<std::vector<Geo::Point3<ScalarType> > > New_PerPatchPos3D;
//        std::vector<std::vector<Geo::Point2<ScalarType> > > New_PerPatchUVs;
//        std::vector<std::vector<std::vector<int> > > New_PerPatchFaces;
        std::vector<std::vector<Geo::Point3<ScalarType> > > New_PerPatchRefinedPos3D;
        std::vector<std::vector<Geo::Point2<ScalarType> > > New_PerPatchRefinedUVs;
        std::vector<std::vector<std::vector<int> > > New_PerPatchRefinedFaces;
        std::vector<std::vector<std::pair<int,int> > > New_PerPatchDevelopabilityEdges;


        for(int i=0;i<PerPatchHasParam.size();i++)
        {
            int OldPatchIDx=i;

            //if no index, was an empty patcj
            if (PatchIdxRemap.count(OldPatchIDx)==0)continue;

            int NewPatchIDx=PatchIdxRemap[OldPatchIDx];

            //allocate if needed
            if (New_PerPatchHasParam.size()<(NewPatchIDx+1))
            {
                New_PerPatchHasParam.resize(NewPatchIDx+1);
//                New_PerPatchPos3D.resize(NewPatchIDx+1);
//                New_PerPatchUVs.resize(NewPatchIDx+1);
//                New_PerPatchFaces.resize(NewPatchIDx+1);
                New_PerPatchRefinedPos3D.resize(NewPatchIDx+1);
                New_PerPatchRefinedUVs.resize(NewPatchIDx+1);
                New_PerPatchRefinedFaces.resize(NewPatchIDx+1);
                New_PerPatchDevelopabilityEdges.resize(NewPatchIDx+1);
            }

            New_PerPatchHasParam[NewPatchIDx]=PerPatchHasParam[OldPatchIDx];
//            New_PerPatchPos3D[NewPatchIDx]=PerPatchPos3D[OldPatchIDx];
//            New_PerPatchUVs[NewPatchIDx]=PerPatchUVs[OldPatchIDx];
//            New_PerPatchFaces[NewPatchIDx]=PerPatchFaces[OldPatchIDx];
            New_PerPatchRefinedPos3D[NewPatchIDx]=PerPatchRefinedPos3D[OldPatchIDx];
            New_PerPatchRefinedUVs[NewPatchIDx]=PerPatchRefinedUVs[OldPatchIDx];
            New_PerPatchRefinedFaces[NewPatchIDx]=PerPatchRefinedFaces[OldPatchIDx];
            New_PerPatchDevelopabilityEdges[NewPatchIDx]=PerPatchDevelopabilityEdges[OldPatchIDx];
        }

        PerPatchHasParam=New_PerPatchHasParam;
//        PerPatchPos3D=New_PerPatchPos3D;
//        PerPatchUVs=New_PerPatchUVs;
//        PerPatchFaces=New_PerPatchFaces;
        PerPatchRefinedPos3D=New_PerPatchRefinedPos3D;
        PerPatchRefinedUVs=New_PerPatchRefinedUVs;
        PerPatchRefinedFaces=New_PerPatchRefinedFaces;
        PerPatchDevelopabilityEdges=New_PerPatchDevelopabilityEdges;

        std::cout<<"DE 3"<<std::endl;
    }

    void UpdatePatchData(const Geo::PatchManaging<ScalarType> &PatchM,
                         const int &IndexPatch) override
    {
        assert(IndexPatch<PatchM.NumPatches());
        assert(RefDevStep>0);

        if (writeDebug)
        {
            std::cout<<std::endl<<std::endl;
            std::cout<<"*** Updating Patch "<<IndexPatch<<std::endl;
            std::cout<<"current allocated Size "<<PerPatchHasParam.size()<<std::endl;

            std::cout<<"--------"<<std::endl;
            for (size_t i=0;i<PerPatchHasParam.size();i++)
            {
                std::cout<<"*** 0-Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            }
        }

        //allocate if needed
        if (IndexPatch>=PerPatchHasParam.size())
        {
//            PerPatchPos3D.resize(IndexPatch+1);
//            PerPatchUVs.resize(IndexPatch+1);
//            PerPatchFaces.resize(IndexPatch+1);
            PerPatchRefinedPos3D.resize(IndexPatch+1);
            PerPatchRefinedUVs.resize(IndexPatch+1);
            PerPatchRefinedFaces.resize(IndexPatch+1);
            PerPatchDevelopabilityEdges.resize(IndexPatch+1);
            PerPatchHasParam.resize(IndexPatch+1,false);
        }
        if (writeDebug)
        {
            std::cout<<"--------"<<std::endl;
            for (size_t i=0;i<PerPatchHasParam.size();i++)
            {
                std::cout<<"*** 1-Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            }
        }
        //can't be parametrized in that case
        if (!PatchM.isDiskLike(IndexPatch)||
                (PatchM.NumBorders(IndexPatch)!=1))
        {
            PerPatchHasParam[IndexPatch]=false;
            return;
        }


//        assert(PerPatchPos3D.size()==PerPatchUVs.size());
//        assert(PerPatchPos3D.size()==PerPatchFaces.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedPos3D.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedUVs.size());
        assert(PerPatchHasParam.size()==PerPatchRefinedFaces.size());
        assert(PerPatchHasParam.size()==PerPatchDevelopabilityEdges.size());
//        assert(PerPatchPos3D.size()==PerPatchHasParam.size());

        //at least one face
        assert(PatchM.SubPatchVertPos[IndexPatch].size()>=3);
        assert(PatchM.SubPatchFaces[IndexPatch].size()>=1);

        //parametrize the subpatch
//        PerPatchHasParam[IndexPatch]=Geo::UVParam<ScalarType>::Arap(PatchM.SubPatchVertPos[IndexPatch],
//                                                                    PatchM.SubPatchFaces[IndexPatch],
//                                                                    PerPatchUVs[IndexPatch],true, 10);

//        PerPatchHasParam[IndexPatch]=Geo::UVParam<ScalarType>::LeastSquaresConformal(PatchM.SubPatchVertPos[IndexPatch],
//                                                                                     PatchM.SubPatchFaces[IndexPatch],
//                                                                                     PerPatchUVs[IndexPatch]);
        std::vector<Geo::Point2<ScalarType> > UVPatch;
        PerPatchHasParam[IndexPatch]=Geo::UVParam<ScalarType>::LeastSquaresConformal(PatchM.SubPatchVertPos[IndexPatch],
                                                                                     PatchM.SubPatchFaces[IndexPatch],
                                                                                     UVPatch);

        assert(PerPatchHasParam[IndexPatch]);

        if (writeDebug)
        {
            std::cout<<"--------"<<std::endl;
            for (size_t i=0;i<PerPatchHasParam.size();i++)
            {
                std::cout<<"*** 2-Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            }
        }

        //then refine to include ruling lines
        Geo::Box2<ScalarType> UVBox;
        //UVBox.Init(PerPatchUVs[IndexPatch]);
        UVBox.Init(UVPatch);

        ScalarType RefStep_min=UVBox.Diag()*0.05;

        //ScalarType RefStep_min=sqrt(Area(PerPatchUVs[IndexPatch],PerPatchFaces[IndexPatch]))*0.05;
        //save the faces

//        PerPatchPos3D[IndexPatch]=PatchM.SubPatchVertPos[IndexPatch];
//        PerPatchFaces[IndexPatch]=PatchM.SubPatchFaces[IndexPatch];

//        //copy the ones need to be refined
//        PerPatchRefinedPos3D[IndexPatch]=PerPatchPos3D[IndexPatch];
//        PerPatchRefinedUVs[IndexPatch]=PerPatchUVs[IndexPatch];
//        PerPatchRefinedFaces[IndexPatch]=PerPatchFaces[IndexPatch];

         //copy the ones need to be refined
         PerPatchRefinedPos3D[IndexPatch]=PatchM.SubPatchVertPos[IndexPatch];
         PerPatchRefinedUVs[IndexPatch]=UVPatch;
         PerPatchRefinedFaces[IndexPatch]=PatchM.SubPatchFaces[IndexPatch];

//        std::vector<Geo::Point3<ScalarType> > RefinedPos3DPatch;
//        std::vector<Geo::Point2<ScalarType> > RefinedUVPatch;
//        std::vector<std::vector<int> > RefinedFacesPatch;
//        std::vector<std::pair<int,int> > DevelopabilityEdgesPatch;

        //MUST BE INITIALIZED IF USED
        std::vector<Field::CrossF<ScalarType> > PatchFaceCurvUV;

        //check single boundary
        assert(PatchM.PatchCorners[IndexPatch].size()==1);
        std::vector<int> CurrPatchCorners=PatchM.PatchCorners[IndexPatch][0];

//        DevelopablePatch<ScalarType>::RefinePatch(PerPatchRefinedPos3D[IndexPatch],
//                                                  PerPatchRefinedUVs[IndexPatch],
//                                                  PerPatchRefinedFaces[IndexPatch],
//                                                  PatchFaceCurvUV,
//                                                  CurrPatchCorners,
//                                                  RefStep_min,
//                                                  //std::min(RefDevStep,RefStep_min),
//                                                  PerPatchDevelopabilityEdges[IndexPatch]);

        DevelopablePatch<ScalarType>::RefinePatch(PerPatchRefinedPos3D[IndexPatch],
                                                  PerPatchRefinedUVs[IndexPatch],
                                                  PerPatchRefinedFaces[IndexPatch],
                                                  PatchFaceCurvUV,
                                                  CurrPatchCorners,
                                                  RefStep_min,
                                                  //std::min(RefDevStep,RefStep_min),
                                                  PerPatchDevelopabilityEdges[IndexPatch]);
    }

    void GetFixedPos(const Geo::PatchManaging<ScalarType> &PatchM,
                     std::vector<Geo::Point3<ScalarType> > &ToFixPos)
    {
        std::vector<Geo::Point3<ScalarType >> CornerPos;
        PatchM.GetAllCornerPos(CornerPos);
        std::set<Geo::Point3<ScalarType> > CornerSet(CornerPos.begin(),CornerPos.end());

        std::vector<Geo::Point3<ScalarType > > TestSolvedPos3D=SolvedPos3D;
        std::vector<std::vector<int> > TestSolvedFaces=Faces;
        RemoveDuplicatedVert(TestSolvedPos3D,TestSolvedFaces);
        //WriteOBJ(std::string("test0.obj"),TestSolvedPos3D,TestSolvedFaces);
        std::vector<size_t> BorderV;
        std::vector<std::vector<int> > NextF;
        std::vector<std::vector<int> > NextE;
        Geo::getFFAdjacency(TestSolvedFaces,NextF,NextE);
        Geo::getBorderVert(TestSolvedFaces,NextF,BorderV);

        if (writeDebug)
            std::cout<<"All Borders 1:"<<BorderV.size()<<std::endl;

        ToFixPos.clear();
        for (size_t i=0;i<BorderV.size();i++)
        {
            Geo::Point3<ScalarType> CurrP=TestSolvedPos3D[BorderV[i]];
            if (CornerSet.count(CurrP)>0)ToFixPos.push_back(CurrP);
        }
        if (writeDebug)
            std::cout<<"Need Fixing:"<<ToFixPos.size()<<std::endl;
    }

    bool UpdateGlobalData(const Geo::PatchManaging<ScalarType> &PatchM)override
    {
        //        SolvedVertDistances.clear();
        //        SolvedFaceDistances.clear();
        //        SolvedVertDistances.resize(SolvedPos3D.size(),MaxErr);
        //        SolvedFaceDistances.resize(Faces.size(),MaxErr);

        if (writeDebug)
            std::cout<<"UPDATING GLOBAL DATA"<<std::endl;

        //assert(PatchM.NumPatches()==PerPatchUVs.size());
        assert(PatchM.NumPatches()==PerPatchDevelopabilityEdges.size());
        assert(PatchM.NumPatches()==PerPatchHasParam.size());
        assert(PatchM.NumPatches()==PerPatchRefinedPos3D.size());
        assert(PatchM.NumPatches()==PerPatchRefinedUVs.size());
        assert(PatchM.NumPatches()==PerPatchRefinedFaces.size());

        PatchM.ComposeMeshFromPatches(SolvedPos3D,Faces);

        RefinedTargetPos3D.clear();
        RefinedSolvedPos3D.clear();
        RefinedFaces.clear();
//        SolvedPos3D.clear();
//        Faces.clear();

        bool HasParam=true;

        if (writeDebug)
            std::cout<<"appending mesh"<<std::endl;

        int YesParam=0;
        int NotParam=0;
        for (size_t i=0;i<PatchM.NumPatches();i++)
        {
            //std::cout<<"Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            if (PatchM.isEmpty(i))continue;

            HasParam&=PerPatchHasParam[i];
            if (PerPatchHasParam[i])
                YesParam++;
            else
                NotParam++;

//            AppendMesh(SolvedPos3D,
//                       Faces,
//                       PerPatchPos3D[i],
//                       PerPatchFaces[i]);

            AppendMesh(RefinedTargetPos3D,
                       RefinedFaces,
                       PerPatchRefinedPos3D[i],
                       PerPatchRefinedFaces[i]);
        }

        RefinedSolvedPos3D=RefinedTargetPos3D;
        //then check if can solve
        if (writeDebug)
        {
            std::cout<<"Yes Param:"<<YesParam<<std::endl;
            std::cout<<"No Param:"<<NotParam<<std::endl;

            std::cout<<"current allocated Size "<<PerPatchHasParam.size()<<std::endl;

            std::cout<<"--------"<<std::endl;
            for (size_t i=0;i<PerPatchHasParam.size();i++)
            {
                std::cout<<"*** G-Has Param  "<<PerPatchHasParam[i]<<" Empty "<<PatchM.isEmpty(i)<<std::endl;
            }
        }

        SolvedVertDistances.clear();
        SolvedFaceDistances.clear();
        SolvedVertDistances.resize(SolvedPos3D.size(),MaxErr);
        SolvedFaceDistances.resize(Faces.size(),MaxErr);

        if (!HasParam)return false;

        if (writeDebug)
            std::cout<<"mapping developability constraints"<<std::endl;

        //then map the developabilty constraints
        std::set<std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > > DevelConstrPos;
        for (size_t i=0;i<PatchM.NumPatches();i++)
        {
            for (size_t j=0;j<PerPatchDevelopabilityEdges[i].size();j++)
            {
                int VIdx0=PerPatchDevelopabilityEdges[i][j].first;
                int VIdx1=PerPatchDevelopabilityEdges[i][j].second;
                assert(VIdx0>=0);
                assert(VIdx1>=0);
                assert(VIdx0<(int)PerPatchRefinedPos3D[i].size());
                assert(VIdx1<(int)PerPatchRefinedPos3D[i].size());
                Geo::Point3<ScalarType> Pos0=PerPatchRefinedPos3D[i][VIdx0];
                Geo::Point3<ScalarType> Pos1=PerPatchRefinedPos3D[i][VIdx1];
                std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > KeyE(std::min(Pos0,Pos1),std::max(Pos0,Pos1));
                DevelConstrPos.insert(KeyE);
            }
        }

        SolvedDevelopabilityEdges.clear();

        if (writeDebug)
            std::cout<<"re-adding constraints in global mesh"<<std::endl;

        //then re-add the edges on the complete mesh
        for (size_t i=0;i<RefinedFaces.size();i++)
        {
            assert(RefinedFaces[i].size()==3);
            for (size_t j=0;j<3;j++)
            {
                int VIdx0=RefinedFaces[i][j];
                int VIdx1=RefinedFaces[i][(j+1)%3];
                assert(VIdx0>=0);
                assert(VIdx1>=0);
                assert(VIdx0<(int)RefinedTargetPos3D.size());
                assert(VIdx1<(int)RefinedTargetPos3D.size());
                Geo::Point3<ScalarType> Pos0=RefinedTargetPos3D[VIdx0];
                Geo::Point3<ScalarType> Pos1=RefinedTargetPos3D[VIdx1];
                std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > KeyE(std::min(Pos0,Pos1),std::max(Pos0,Pos1));
                if (DevelConstrPos.count(KeyE)==0)continue;
                SolvedDevelopabilityEdges.push_back(std::pair<int,int> (std::min(VIdx0,VIdx1),std::max(VIdx0,VIdx1)));
            }
        }
        std::sort(SolvedDevelopabilityEdges.begin(), SolvedDevelopabilityEdges.end());
        auto  last = std::unique(SolvedDevelopabilityEdges.begin(), SolvedDevelopabilityEdges.end());
        SolvedDevelopabilityEdges.erase(last, SolvedDevelopabilityEdges.end());

        //        //then check if can solve
        //        if (!HasParam)return false;

        if (writeDebug)
            std::cout<<"solving"<<std::endl;

        //initialize solver
        DevelopableApproximation<ScalarType> DevApprox(RefinedTargetPos3D,
                                                       RefinedSolvedPos3D,
                                                       RefinedFaces,
                                                       SolvedDevelopabilityEdges);

        //get the ones to be fixed
        std::vector<Geo::Point3<ScalarType> > ToFixPos;
        GetFixedPos(PatchM,ToFixPos);

        DevApprox.Init(ToFixPos);

        DevApprox.Solve();

        if (writeDebug)
            std::cout<<"remapping back"<<std::endl;

        //then map back to the unrefined mesh
        std::map<Geo::Point3<ScalarType>, int> PosToIDX;
        for (size_t i=0;i<RefinedTargetPos3D.size();i++)
            PosToIDX[RefinedTargetPos3D[i]]=i;

        //save old positions
        std::vector<Geo::Point3<ScalarType> > TargetPos=SolvedPos3D;

        //update to new one
        for (size_t i=0;i<SolvedPos3D.size();i++)
        {
            assert(PosToIDX.count(SolvedPos3D[i])>0);
            int IndexRef=PosToIDX[SolvedPos3D[i]];
            assert(IndexRef>=0);
            assert(IndexRef<RefinedSolvedPos3D.size());
            SolvedPos3D[i]=RefinedSolvedPos3D[IndexRef];
        }
        if (writeDebug)
            std::cout<<"update distances"<<std::endl;

        //SolvedVertDistances.clear();
        for (size_t i=0;i<SolvedPos3D.size();i++)
            SolvedVertDistances[i]=(SolvedPos3D[i]-TargetPos[i]).Norm();

        //SolvedFaceDistances.clear();
        for (size_t i=0;i<Faces.size();i++)
        {
            ScalarType Avg=0;
            int IndexV0=Faces[i][0];
            int IndexV1=Faces[i][1];
            int IndexV2=Faces[i][2];
            assert(IndexV0<SolvedVertDistances.size());
            assert(IndexV1<SolvedVertDistances.size());
            assert(IndexV2<SolvedVertDistances.size());
            Avg+=SolvedVertDistances[IndexV0];
            Avg+=SolvedVertDistances[IndexV1];
            Avg+=SolvedVertDistances[IndexV2];
            Avg/=3;
            SolvedFaceDistances[i]=Avg;
        }

        if (writeDebug)
            std::cout<<"DONE"<<std::endl;

        return true;
    }


    void UpdateAllPatches(const Geo::PatchManaging<ScalarType> &PatchM)
    {
        PerPatchHasParam.clear();
//        PerPatchPos3D.clear();
//        PerPatchUVs.clear();
//        PerPatchFaces.clear();
        PerPatchRefinedPos3D.clear();
        PerPatchRefinedUVs.clear();
        PerPatchRefinedFaces.clear();
        PerPatchDevelopabilityEdges.clear();
        SolvedPos3D.clear();
        Faces.clear();

        SolvedVertDistances.clear();
        SolvedFaceDistances.clear();

        SolvedDevelopabilityEdges.clear();
        RefinedTargetPos3D.clear();
        RefinedSolvedPos3D.clear();
        RefinedFaces.clear();

        for (size_t i=0;i<PatchM.NumPatches();i++)
        {
            if (PatchM.isEmpty(i))continue;
            UpdatePatchData(PatchM,i);
        }
    }

    //    bool IsCorrect(const PatchManaging<ScalarType> &PatchM)const override
    //    {(void)PatchM; return true;}


    virtual void GetPerFaceScalar(const Geo::PatchManaging<ScalarType> &PatchM,
                                  const int &IndexPatch,
                                  std::vector<ScalarType> &FaceV)const override
    {
        assert(IndexPatch<PatchM.NumPatches());
        assert(IndexPatch<PatchM.SubPatchFacesToOriginal.size());
        for (size_t i=0;i<PatchM.SubPatchFacesToOriginal[IndexPatch].size();i++)
        {
            int IndexF=PatchM.SubPatchFacesToOriginal[IndexPatch][i];
            assert(IndexF>=0);
            assert(IndexF<SolvedFaceDistances.size());
            FaceV.push_back(SolvedFaceDistances[IndexF]);
        }
//        assert(IndexPatch<PerPatchFaces.size());
//        for (size_t i=0;i<PerPatchFaces[IndexPatch].size();i++)
//                    {
//                        int IndexF=PerPatchFaces[IndexPatch][i];
//                        assert(IndexF>=0);
//                        assert(IndexF<SolvedFaceDistances.size());
//                        FaceV.push_back(SolvedFaceDistances[IndexF]);
//                    }
    }

    bool IsCorrect(const Geo::PatchManaging<ScalarType> &PatchM,
                   const int &IndexPatch)const override
    {
        assert(MaxErr>0);
        assert(IndexPatch>=0);
        assert(IndexPatch<PatchM.NumPatches());

        //can't be parametrized in that case
        //std::cout<<"test UV"<<std::endl;

        if (!PatchM.isDiskLike(IndexPatch))return false;
        if (PatchM.NumBorders(IndexPatch)!=1)return false;
        if (SolvedFaceDistances.size()==0)return false;

        std::vector<ScalarType> FaceV;
        GetPerFaceScalar(PatchM,IndexPatch,FaceV);
        for (size_t i=0;i<FaceV.size();i++)
              if (FaceV[i]>MaxErr)return false;

//        assert(IndexPatch<PatchM.SubPatchFacesToOriginal.size());
//        for (size_t i=0;i<PatchM.SubPatchFacesToOriginal[IndexPatch].size();i++)
//        {
//            int IndexF=PatchM.SubPatchFacesToOriginal[IndexPatch][i];
//            assert(IndexF<SolvedFaceDistances.size());
//            ScalarType Dist=SolvedFaceDistances[IndexF];
//            if (Dist>MaxErr)
//            {
//                std::cout<<"Dist: "<<Dist<<std::endl;
//                std::cout<<"Max Dist: "<<MaxErr<<std::endl;
//                return false;
//            }
//        }

        //return true;
        //assert(IndexPatch<PatchM.SubPatchFacesToOriginal[IndexPatch].size());
        //for (size_t i=0;i<PatchM.SubPatchFacesToOriginal[IndexPatch].size();i++)
        //            assert(IndexPatch<PerPatchUVs.size());
        //            assert(IndexPatch<PerPatchUVDists.size());
        //            assert(PerPatchUVs[IndexPatch].size()==PatchM.SubPatchVertPos[IndexPatch].size());



        //            //then compute the max (considering the percentile)
        //            ScalarType testD=MaxPercentile(PerPatchUVDists[IndexPatch],Percentile);
        //            //std::cout<<"test distortion:"<<testD<<std::endl;
        //            if (testD>MaxDist)return false;

        return true;
    }

    std::string Name()const override
    {return std::string("developability");}



    void Init(const ScalarType _MaxErr,const ScalarType _RefDevStep)
    {
        MaxErr=_MaxErr;
        RefDevStep=_RefDevStep;
    }

    DevelopabilityCondition(std::vector<Geo::Point3<ScalarType> > &_SolvedPos3D,
                            std::vector<std::vector<int> > &_Faces):
        SolvedPos3D(_SolvedPos3D),
        Faces(_Faces)
    {
        MaxErr=-1;
        RefDevStep=-1;
        //Percentile=0.02;
        SolvedVertDistances=std::vector<ScalarType>(SolvedPos3D.size(),MaxErr);
        SolvedFaceDistances=std::vector<ScalarType>(Faces.size(),MaxErr);
        writeDebug=false;
        //DType=_DType;
        //UVParamType=_UVParamType;
        //MaxDist=_MaxDist;
        //Percentile=0.02;
    }
};

#endif
