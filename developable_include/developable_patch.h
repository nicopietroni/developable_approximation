#ifndef DEVELOPABLE_PATCH
#define DEVELOPABLE_PATCH

#include <point3.h>
#include <point2.h>
#include "cross_field.h"
#include "eigen_interface.h"
#include <box2.h>
#include <Space_Query/triangle_grid_2D.h>
#include <Space_Query/segment_grid_2D.h>
#include <Space_Query/triangle_grid_3D.h>

#include <mesh_refine.h>
#include <mesh_functions.h>
#include <mesh_sampling.h>
#include <triangle2.h>
#include <connectivity.h>
#include <segment2.h>
#include <segment3.h>
#include <cross_field_functions.h>
#include "IO/io_obj.h"

#define MINSAMPLE_POINTS 10
#define MINSAMPLE_SEGS 3
#define MAX_ATTEMPT 4
#define LENGHT_SAMPLE 10

template <class ScalarType>
class DevelopablePatch
{

    //    //LAST VERSION
    static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg0,
                                 const Geo::Segment2<ScalarType> &seg1)
    {
        ScalarType D0S0=Geo::Distance(seg0.P(0),seg1);
        ScalarType D1S0=Geo::Distance(seg0.P(1),seg1);
        ScalarType D0=std::max(D0S0,D1S0);
        ScalarType D0S1=Geo::Distance(seg1.P(0),seg0);
        ScalarType D1S1=Geo::Distance(seg1.P(1),seg0);
        ScalarType D1=std::max(D0S1,D1S1);
        return(std::min(D0,D1));
    }

    static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg_test,
                                 const std::vector<Geo::Segment2<ScalarType> > &SegSet)
    {
        ScalarType minD=std::numeric_limits<ScalarType>::max();
        for (size_t i=0;i<SegSet.size();i++)
            minD=std::min(minD,MaxSegDist(seg_test,SegSet[i]));
        return minD;
    }

    static bool IntersectSeg(const Geo::Segment2<ScalarType> &seg_test,
                             const std::vector<Geo::Segment2<ScalarType> > &SegSet)
    {
        ScalarType lambda=0;
        for (size_t i=0;i<SegSet.size();i++)
            if (Geo::Intersect(seg_test,SegSet[i],lambda))return true;
        return false;
    }

    static ScalarType DistanceSeg(const Geo::Segment2<ScalarType> &Seg0,
                                  const std::vector<Geo::Segment2<ScalarType> > &SegSet)
    {
        ScalarType minD=std::numeric_limits<ScalarType>::max();
        for (size_t i=0;i<SegSet.size();i++)
        {
            Geo::Point2<ScalarType> p0,p1;
            ScalarType Dist=ClosestPoint(Seg0,SegSet[i],p0,p1);
            minD=std::min(minD,Dist);
        }
        return(minD);
    }

    static Geo::Point2<ScalarType> InterpolateDir(const Geo::Point2<ScalarType> &Dir0,
                                                  const Geo::Point2<ScalarType> &Dir1,
                                                  const ScalarType &delta)
    {
        Geo::Point2<ScalarType> Dir0N=Dir0;
        Geo::Point2<ScalarType> Dir1N=Dir1;
        Dir0N.Normalize();
        Dir1N.Normalize();
        assert(delta>=0);
        assert(delta<=1);

        //std::cout<<"Cross:"<<Geo::Cross(Dir0N,Dir1N)<<std::endl;
        //assert(Geo::Cross(Dir0N,Dir1N)>0);

        //        ScalarType Angle0=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);//Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);
        //        ScalarType Angle1=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir1N);
        //        if (Geo::Cross(Dir0N,Dir1N)<0)
        //            std::swap(Dir0N,Dir1N);

        ScalarType AngleDiff=Geo::AngleRad(Dir0N,Dir1N);
        //ScalarType AngleDiff=-Geo::PositiveAngleRad(Dir0N,Dir1N);
        ScalarType AngleRot=AngleDiff*(1-delta);
        //  ScalarType AngleDiff0=Geo::PositiveAngleRad(Dir0N,Dir1N);
        //        ScalarType AngleDiff1=Geo::PositiveAngleRad(Dir1N,Dir0N);
        //std::cout<<"Sum:"<<AngleDiff0+AngleDiff1<<std::endl;
        //ScalarType AngleInterp=Angle1+(delta*AngleDiff1);
        //Geo::Point2<ScalarType> Interp_dir=Geo::Point2<ScalarType>(cos(AngleInterp),sin(AngleInterp));
        //Geo::Point2<ScalarType> Interp_dir=Dir0N*delta+Dir1*(1-delta);
        Geo::Point2<ScalarType> Interp_dir;
        Interp_dir.X = Dir0N.X * std::cos(AngleRot) - Dir0N.Y * std::sin(AngleRot);
        Interp_dir.Y = Dir0N.X * std::sin(AngleRot) + Dir0N.Y * std::cos(AngleRot);
        return Interp_dir;
    }



    static void AddGreedyByDist(const Geo::Segment2<ScalarType> &Seg0,
                                const Geo::Segment2<ScalarType> &Seg1,
                                const ScalarType &TargetD,
                                std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    {
        std::vector<bool> Selected(CandidateSeg.size(),false);
        std::vector<bool> Discarded(CandidateSeg.size(),false);
        std::vector<Geo::Segment2<ScalarType> > TestSeg;
        //        TestSeg.push_back(Seg0);
        //        TestSeg.push_back(Seg1);

        bool has_added=false;
        do{
            //get the next to add
            ScalarType maxDist=0;
            int bestIdx=-1;

            has_added=false;
            for (int i=0;i<(int)CandidateSeg.size();i++)
            {
                if (Selected[i])continue;
                if (Discarded[i])continue;
                ScalarType CurrD=MaxSegDist(CandidateSeg[i],TestSeg);//DistanceSeg(CandidateSeg[i],TestSeg);//
                if (CurrD<TargetD)
                {
                    Discarded[i]=true;
                    continue;
                }
                if (CurrD<maxDist)continue;
                if (IntersectSeg(CandidateSeg[i],TestSeg))
                {
                    Discarded[i]=true;
                    continue;
                }

                bestIdx=i;
                maxDist=CurrD;
            }

            //std::cout<<"DIst:"<<maxDist<<std::endl;
            //std::cout<<"bestIdx:"<<bestIdx<<std::endl;
            //std::cout<<"Target D:"<<TargetD<<std::endl;

            if ((bestIdx!=-1)&&(maxDist>TargetD))
                //if (bestIdx!=-1)
            {
                Selected[bestIdx]=true;
                TestSeg.push_back(CandidateSeg[bestIdx]);
                has_added=true;
            }

        }while (has_added);

        std::vector<Geo::Segment2<ScalarType> > Filtered_Seg;
        for (size_t i=0;i<Selected.size();i++)
        {
            if (!Selected[i])continue;
            Filtered_Seg.push_back(CandidateSeg[i]);
        }
        //        std::cout<<"Initial:"<<CandidateSeg.size()<<std::endl;
        //        std::cout<<"Filtered:"<<Filtered_Seg.size()<<std::endl;
        CandidateSeg=Filtered_Seg;
    }

    static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
                                                                  const Geo::Segment2<ScalarType> &Seg1,
                                                                  const ScalarType &delta)
    {
        assert(delta>=0);
        assert(delta<=1);
        Geo::Point2<ScalarType> Dir0=Seg0.P(1)-Seg0.P(0);
        Geo::Point2<ScalarType> Dir1=Seg1.P(0)-Seg1.P(1);
        Dir0.Normalize();
        Dir1.Normalize();

        ScalarType delta_interp=delta;
        if (Geo::Cross(Dir0,Dir1)<0)
        {
            std::swap(Dir0,Dir1);
            delta_interp=1-delta_interp;
        }
        return InterpolateDir(Dir0,Dir1,delta_interp);
    }

    static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
                                                                  const Geo::Segment2<ScalarType> &Seg1,
                                                                  const Geo::Point2<ScalarType> &Pos)
    {
        ScalarType Dist0=Geo::Distance(Seg0,Pos);
        ScalarType Dist1=Geo::Distance(Seg1,Pos);

        ScalarType Cross0=Geo::Cross((Seg0.P(1)-Seg0.P(0)),(Pos-Seg0.P(0)));
        ScalarType Cross1=Geo::Cross((Seg1.P(1)-Seg1.P(0)),(Pos-Seg1.P(0)));

        ScalarType delta=0.5;

        if ((Cross0<0)&&(Cross1>0))
            delta=0;

        if ((Cross0>0)&&(Cross1>0))
            delta=1-Dist0/(Dist0+Dist1);

        if ((Cross0>0)&&(Cross1<0))
            delta=1;

        if ((Cross0<0)&&(Cross1<0))
            delta=1-Dist0/(Dist0+Dist1);
        //assert(0);

        return (InterpolateDirFromSideSegments(Seg0,Seg1,delta));
    }

    static void SampleSegmentGenPos(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                    const std::vector<std::vector<int> > &Faces,
                                    const ScalarType StepSize,
                                    std::vector<Geo::Point2<ScalarType> > &Samples)
    {
        Samples.clear();

        std::vector<Geo::Point2<ScalarType> > AllSamples;
        for (size_t i=0;i<Faces.size();i++)
        {
            int IndexV0=Faces[i][0];
            int IndexV1=Faces[i][1];
            int IndexV2=Faces[i][2];
            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
            Geo::Point2<ScalarType> P2=VertPosUV[IndexV2];
            Geo::Point2<ScalarType> BaryP=(P0+P1+P2)/3;
            AllSamples.push_back(BaryP);
        }
        if (StepSize==0){Samples=AllSamples;return;}

        ScalarType currRadius=StepSize;
        std::vector<int> Selected;
        do{
            Selected.clear();
            Geo::MeshSampling<ScalarType>::SampleRadiusUV(AllSamples,currRadius,Selected);
            currRadius/=2;
        }while((Selected.size()!=AllSamples.size())&&(Selected.size()<MINSAMPLE_POINTS));

        for (size_t i=0;i<Selected.size();i++)
        {
            int IndexS=Selected[i];
            assert(IndexS>=0);
            assert(IndexS<AllSamples.size());
            Samples.push_back(AllSamples[IndexS]);
        }
    }

    //    static void SampleSegmentGenPos(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                    const std::vector<std::vector<int> > &Faces,
    //                                    const ScalarType StepSize,
    //                                    std::vector<Geo::Point2<ScalarType> > &Samples)
    //    {
    //        Samples.clear();
    //        std::vector<std::vector<int> > NextF,NextE;
    //        Geo::getFFAdjacency(Faces,NextF,NextE);
    //        std::vector<Geo::Point2<ScalarType> > AllSamples;
    //        for (size_t i=0;i<Faces.size();i++)
    //        {
    //            bool has_border=false;
    //            has_border|=(NextF[i][0]==-1);
    //            has_border|=(NextF[i][1]==-1);
    //            has_border|=(NextF[i][2]==-1);
    //            if (!has_border)continue;

    //            int IndexV0=Faces[i][0];
    //            int IndexV1=Faces[i][1];
    //            int IndexV2=Faces[i][2];
    //            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
    //            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
    //            Geo::Point2<ScalarType> P2=VertPosUV[IndexV2];
    //            Geo::Point2<ScalarType> BaryP=(P0+P1+P2)/3;
    //            AllSamples.push_back(BaryP);
    //        }
    //        Samples=AllSamples;
    //    }

    static void DeriveSegments(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                               //const std::vector<std::vector<int> > &Faces,
                               std::vector<Geo::Point2<ScalarType> > &InitSamples,
                               const Geo::Segment2<ScalarType> &Seg0,
                               const Geo::Segment2<ScalarType> &Seg1,
                               const ScalarType StepSize,
                               const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                               const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                               std::vector<Geo::Segment2<ScalarType> > &SampledSeg)
    {
        // Get the current time point
        //        auto start_time = std::chrono::high_resolution_clock::now();

        SampledSeg.clear();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);

        for (size_t i=0;i<InitSamples.size();i++)
        {
            Geo::Point2<ScalarType> BaryP=InitSamples[i];//(P0+P1+P2)/3;
            Geo::Point2<ScalarType> Dir=InterpolateDirFromSideSegments(Seg0,Seg1,BaryP);
            Dir.Normalize();
            Dir=Dir*UVBox.Diag();
            Geo::Point2<ScalarType> EndP0,EndP1;
            int SegIdx;
            bool found0=SegIndex2D.FirstInteresect(BorderSeg,BaryP,Dir,SegIdx,EndP0);
            bool found1=SegIndex2D.FirstInteresect(BorderSeg,BaryP,-Dir,SegIdx,EndP1);
            assert(found0);
            assert(found1);
            SampledSeg.push_back(Geo::Segment2<ScalarType>(EndP0,EndP1));
        }

        //        // Get the current time point again
        //        auto end_time0 = std::chrono::high_resolution_clock::now();

        //        // Calculate the duration between the two time points
        //        auto duration0 = std::chrono::duration_cast<std::chrono::milliseconds>(end_time0 - start_time);

        //        // Print the result
        //        std::cout << "Time elapsed: 0 " << duration0.count() << " milliseconds" << std::endl;

        AddGreedyByDist(Seg0,Seg1,StepSize,SampledSeg);
        //std::cout<<"Sampled Segs:"<<SampledSeg.size()<<std::endl;
        //        auto end_time1 = std::chrono::high_resolution_clock::now();

        //        // Calculate the duration between the two time points
        //        auto duration1 = std::chrono::duration_cast<std::chrono::milliseconds>(end_time1 - end_time0);

        //        // Print the result
        //        std::cout << "Time elapsed: 1 " << duration1.count() << " milliseconds" << std::endl;
    }

    static Geo::Segment2<ScalarType> GetSegmentSide(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                                    const std::vector<int> &CornersIDX,
                                                    const int IndexSide)
    {
        assert(IndexSide>=0);
        assert(IndexSide<CornersIDX.size());
        int NumSides=CornersIDX.size();
        int C0=CornersIDX[IndexSide];
        int C1=CornersIDX[(IndexSide+1)%NumSides];
        Geo::Point2<ScalarType> P0=VertPosUV[C0];
        Geo::Point2<ScalarType> P1=VertPosUV[C1];
        Geo::Segment2<ScalarType> SideSeg(P0,P1);
        return SideSeg;
    }

    static Geo::Segment2<ScalarType> GetSegmentVert(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                                    const std::vector<int> &CornersIDX,
                                                    const int IndexCorn)
    {
        assert(IndexCorn>=0);
        assert(IndexCorn<CornersIDX.size());
        int NumSides=CornersIDX.size();
        int C0=CornersIDX[(IndexCorn+NumSides-1)%NumSides];
        int C1=CornersIDX[(IndexCorn+1)%NumSides];
        Geo::Point2<ScalarType> P0=VertPosUV[C0];
        Geo::Point2<ScalarType> P1=VertPosUV[C1];

        //move on the vertex
        //        Geo::Point2<ScalarType> Dir=P0-P1;
        //        ScalarType L=Dir.Norm();
        //        Dir.Normalize();

        //        int C=CornersIDX[IndexCorn];
        //        Geo::Point2<ScalarType> P=VertPosUV[C];
        //        P0=P+Dir*L;
        //        P1=P-Dir*L;
        Geo::Segment2<ScalarType> SideSeg(P0,P1);
        return SideSeg;
    }

    static void InitBorderSearch(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                 const std::vector<std::vector<int> > &Faces,
                                 std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                 Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    {
        BorderSeg.clear();
        //initialize the grid with borders
        std::vector<std::pair<int,int> > BorderE;
        Geo::getBorderEdges(Faces,BorderE);

        for (size_t i=0;i<BorderE.size();i++)
        {
            int IndexV0=BorderE[i].first;
            int IndexV1=BorderE[i].second;
            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<VertPosUV.size());
            assert(IndexV1<VertPosUV.size());
            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
            BorderSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
        }
        SegIndex2D.Init(BorderSeg);
    }

    static void InitBorderSearch(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                 const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                 const std::vector<std::vector<int> > &Faces,
                                 std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                 std::vector<Geo::Segment2<ScalarType> > &BorderSeg3D,
                                 Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    {
        BorderSeg.clear();
        //initialize the grid with borders
        std::vector<std::pair<int,int> > BorderE;
        Geo::getBorderEdges(Faces,BorderE);

        for (size_t i=0;i<BorderE.size();i++)
        {
            int IndexV0=BorderE[i].first;
            int IndexV1=BorderE[i].second;
            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<VertPosUV.size());
            assert(IndexV1<VertPosUV.size());

            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
            BorderSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));

            Geo::Point2<ScalarType> P3D0=VertPos3D[IndexV0];
            Geo::Point2<ScalarType> P3D1=VertPos3D[IndexV1];
            BorderSeg3D.push_back(Geo::Segment3<ScalarType>(P3D0,P3D0));
        }
        SegIndex2D.Init(BorderSeg);
    }

public:

    static void SplitSegBoundary(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                 const std::vector<std::vector<int> > &Faces,
                                 const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                 const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                 const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                 std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    {
        //initialize search data structures

        std::vector<Geo::Segment2<ScalarType> > FinalSeg;

        //std::cout<<"total "<<CandidateSeg.size()<<std::endl;
        for (size_t i=0;i<CandidateSeg.size();i++)
        {
            Geo::Segment2<ScalarType> test_seg=CandidateSeg[i];
            Geo::Point2<ScalarType> P0=test_seg.P(0);
            Geo::Scale(test_seg,1.01);

            std::vector<int> IntSegIdx;
            std::vector<Geo::Point2<ScalarType> > IntSegPos;
            SegIndex2D.InteresectSeg(BorderSeg,test_seg,IntSegIdx,IntSegPos);

            //then sort from forst to last
            //std::cout<<"Int size:"<<IntSegPos.size()<<std::endl;

            if (IntSegPos.size()==0)continue;
            if ((IntSegPos.size()%2)==1)continue;
            //std::cout<<"DEDE"<<std::endl;
            //assert(IntSegPos.size()>=2);

            std::vector<std::pair<ScalarType,Geo::Point2<ScalarType> > > DistPos;
            for (size_t j=0;j<IntSegPos.size();j++)
            {
                ScalarType Dist=(P0-IntSegPos[j]).Norm();
                DistPos.push_back(std::pair<ScalarType,Geo::Point2<ScalarType> >(Dist,IntSegPos[j]));
            }
            std::sort(DistPos.begin(),DistPos.end());

            for (size_t j=0;j<DistPos.size()-1;j++)
            {

                Geo::Point2<ScalarType> P0=DistPos[j].second;
                Geo::Point2<ScalarType> P1=DistPos[j+1].second;
                Geo::Point2<ScalarType> AvgPos=(P0+P1)/2;
                int FacesIn;
                Geo::Point3<ScalarType> BaryCoords;
                bool IsInAvg=TriIndex2D.FirstTrianglesOverPoint(VertPosUV,Faces,AvgPos,FacesIn,BaryCoords);

                if (IsInAvg)
                    FinalSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
            }
        }
        //std::cout<<"Num Fin Seg:"<<FinalSeg.size()<<std::endl;
        CandidateSeg=FinalSeg;
    }

    static void SampleParallelAtAngle(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                      const std::vector<std::vector<int> > &Faces,
                                      const ScalarType StepSize,const ScalarType Angle,
                                      const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                      const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                      const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                      std::vector<Geo::Segment2<ScalarType> > &SegmentsGroups)
    {
        Geo::Point2<ScalarType> DirTrace(cos(Angle),sin(Angle));
        Geo::Point2<ScalarType> DirMov(cos(Angle+M_PI/2),sin(Angle+M_PI/2));
        DirMov.Normalize();
        DirTrace.Normalize();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        Geo::Point2<ScalarType> Center=UVBox.Center();
        ScalarType LenghtMax=UVBox.Diag()/2;
        Geo::Point2<ScalarType> StartP=Center-DirMov*LenghtMax;
        int StepNum=ceil((LenghtMax*2)/StepSize);

        SegmentsGroups.clear();
        for (int s=0;s<StepNum;s++)
        {
            Geo::Point2<ScalarType> P0=StartP-DirTrace*LenghtMax;
            Geo::Point2<ScalarType> P1=StartP+DirTrace*LenghtMax;
            Geo::Segment2<ScalarType> Seg(P0,P1);
            SegmentsGroups.push_back(Seg);
            StartP+=(DirMov*(2*StepSize));
        }

        SplitSegBoundary(VertPosUV,Faces,BorderSeg,SegIndex2D,TriIndex2D,SegmentsGroups);
    }

    static void SampleSegGroupsNoCorners(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                         const std::vector<std::vector<int> > &Faces,
                                         const ScalarType StepSize,
                                         const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                         std::vector<std::vector<Geo::Segment2<ScalarType> > > &SegmentsGroups)
    {
        //Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        int IntervalAngle=10;
        ScalarType AngleStep=M_PI/(ScalarType)IntervalAngle;
        SegmentsGroups.clear();
        for (size_t i=0;i<IntervalAngle;i++)
        {
            //std::cout<<"step A"<<std::endl;
            SegmentsGroups.resize(SegmentsGroups.size()+1);
            SampleParallelAtAngle(VertPosUV,Faces,StepSize,AngleStep*i,
                                  BorderSeg,SegIndex2D,TriIndex2D,
                                  SegmentsGroups.back());
        }
    }

    static void SampleSegGroupsTwoCorners(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                          const std::vector<std::vector<int> > &Faces,
                                          const std::vector<int> &CornersIDX,
                                          const ScalarType StepSize,
                                          const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                          std::vector<std::vector<Geo::Segment2<ScalarType> > > &SegmentsGroups)
    {
        assert(CornersIDX.size()==2);
        int IndexV0=CornersIDX[0];
        int IndexV1=CornersIDX[1];

        Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
        Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
        Geo::Point2<ScalarType> Dir=P1-P0;

        Dir.Normalize();
        Geo::Point2<ScalarType> RefDir(1,0);
        if (Geo::Dot(Dir,RefDir)<0)
            Dir=-Dir;

        ScalarType Angle0=Geo::AngleRad(RefDir,Dir);
        ScalarType Angle1=Angle0+M_PI/2;

        //Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        SegmentsGroups.resize(2);
        SampleParallelAtAngle(VertPosUV,Faces,StepSize,Angle0,
                              BorderSeg,SegIndex2D,TriIndex2D,
                              SegmentsGroups[0]);

        SampleParallelAtAngle(VertPosUV,Faces,StepSize,Angle1,
                              BorderSeg,SegIndex2D,TriIndex2D,
                              SegmentsGroups[1]);
    }

    //    static void SampleSegmentGenPos(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                    const std::vector<std::vector<int> > &Faces,
    //                                    const ScalarType StepSize,
    //                                    std::vector<Geo::Point2<ScalarType> > &Samples,
    //                                    int MinSample)
    //    {
    //        //sample points
    //        int MaxSteps=MAX_ATTEMPT;
    //        ScalarType currStepSize=StepSize;
    //        //more in order to go below zero and do the last sample
    //        ScalarType intervalDecr=1.001*currStepSize/(ScalarType)MaxSteps;
    //        int CurrStep=0;
    //        do
    //        {
    //            currStepSize=std::max(currStepSize,(ScalarType)0);
    //            SamplePos(VertPosUV,Faces,currStepSize,Samples);
    //            currStepSize-=intervalDecr;
    //            CurrStep++;
    //        }while ((CurrStep<MaxSteps)&&(Samples.size()<MinSample));
    //    }

    static void SampleSegGroups(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                const std::vector<std::vector<int> > &Faces,
                                const std::vector<int> &CornersIDX,
                                const ScalarType StepSize,
                                std::vector<std::vector<Geo::Segment2<ScalarType> > > &SegmentsSide,
                                std::vector<std::vector<Geo::Segment2<ScalarType> > > &SegmentsGroups)
    {
        assert(CornersIDX.size()>2);//need to be adressed later
        SegmentsGroups.clear();

        //Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        //sample points
        std::vector<Geo::Point2<ScalarType> > Samples;
        //        int MaxSteps=3;
        //        ScalarType currStepSize=StepSize;
        //        ScalarType intervalDecr=currStepSize/(ScalarType)MaxSteps;
        //        do
        //        {
        //            SamplePos(VertPosUV,Faces,currStepSize,Samples);
        //
        //        }while (Samples.size()<MinSample);

        //SampleSegmentGenPos(VertPosUV,Faces,StepSize/2,Samples);

        SampleSegmentGenPos(VertPosUV,Faces,0,Samples);
        //std::cout<<"Corner Size:"<<CornersIDX.size()<<std::endl;
        //std::cout<<"Sampled Inital points:"<<Samples.size()<<std::endl;
        //get the combinations of side side
        std::set<std::pair<int,int> > SideToSideSet;
        std::set<std::pair<int,int> > SideToVertSet;

        //even only add side to side
        for (int i=0;i<(int)CornersIDX.size();i++)
            for (int j=0;j<(int)CornersIDX.size();j++)
            {
                int Diff0=fabs(i-j);
                int L=CornersIDX.size();
                int Diff=std::min(Diff0,L-Diff0);
                if (Diff<2)continue;
                std::pair<int,int> Key(std::min(i,j),std::max(i,j));
                SideToSideSet.insert(Key);
            }

        std::vector<std::pair<int,int> > SideToSide(SideToSideSet.begin(),SideToSideSet.end());

        //        for (size_t i=0;i<SideToSide.size();i++)
        //            std::cout<<SideToSide[i].first<<","<<SideToSide[i].second<<std::endl;

        //get the combinations of side vert
        if ((CornersIDX.size()%2)==1)
        {
            for (int i=0;i<(int)CornersIDX.size();i++)
            {
                int L=CornersIDX.size();
                int index0=i;
                int index1=(index0+CornersIDX.size()/2+1);
                index1=index1 % L;
                std::pair<int,int> Key(index0,index1);
                SideToVertSet.insert(Key);
            }
        }

        std::vector<std::pair<int,int> > SideToVert(SideToVertSet.begin(),SideToVertSet.end());
        //        for (size_t i=0;i<SideToVertSet.size();i++)
        //            std::cout<<SideToVert[i].first<<","<<SideToVert[i].second<<std::endl;


        //        std::cout<<"Side To Side:"<<SideToSide.size()<<std::endl;
        //        std::cout<<"Side To Vert:"<<SideToVert.size()<<std::endl;

        for (size_t i=0;i<SideToSide.size();i++)
        {
            int IndexS0=SideToSide[i].first;
            int IndexS1=SideToSide[i].second;
            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS0);
            Geo::Segment2<ScalarType> S1=GetSegmentSide(VertPosUV,CornersIDX,IndexS1);

            SegmentsGroups.resize(SegmentsGroups.size()+1);
            SegmentsSide.resize(SegmentsSide.size()+1);
            ScalarType CurrR=StepSize;
            int step=0;
            do{
                DeriveSegments(VertPosUV,Samples,S0,S1,CurrR,BorderSeg,SegIndex2D,SegmentsGroups.back());
                CurrR/=2;
                step++;
            }while ((SegmentsGroups.back().size()<MINSAMPLE_SEGS)&&(step<MAX_ATTEMPT));
            SegmentsSide.back().push_back(S0);
            SegmentsSide.back().push_back(S1);
        }

        for (size_t i=0;i<SideToVert.size();i++)
        {

            int IndexS=SideToVert[i].first;
            int IndexV=SideToVert[i].second;
            //std::cout<<"Checikig side Side:"<<IndexS<<" IndexV:"<<IndexV<<std::endl;
            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS);
            Geo::Segment2<ScalarType> S1=GetSegmentVert(VertPosUV,CornersIDX,IndexV);

            SegmentsGroups.resize(SegmentsGroups.size()+1);
            SegmentsSide.resize(SegmentsSide.size()+1);
            ScalarType CurrR=StepSize;
            int step=0;
            do{
                DeriveSegments(VertPosUV,Samples,S0,S1,CurrR,BorderSeg,SegIndex2D,SegmentsGroups.back());
                CurrR/=2;
                step++;
            }while ((SegmentsGroups.back().size()<MINSAMPLE_SEGS)&&(step<MAX_ATTEMPT));
            SegmentsSide.back().push_back(S0);
            SegmentsSide.back().push_back(S1);
        }
    }

    static bool EsteemLenght(const Geo::Segment2<ScalarType> &TestSeg,
                             const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                             const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                             const std::vector<std::vector<int> > &Faces,
                             const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                             ScalarType &LenghtCurv,ScalarType &LenghtStraight,
                             std::vector<Geo::Point3<ScalarType> > &SampledPos3D,
                             int NumSample=LENGHT_SAMPLE,
                             bool printDBG=false)
    {

        //std::vector<Geo::Point2<ScalarType> >  SampledPos2D;

        //scale a bit less to be sure to stay inside
        Geo::Segment2<ScalarType> ScaledSeg=TestSeg;
        Scale(ScaledSeg,0.99999);
        Geo::Point3<ScalarType> SampledPos;
        ScalarType StepSize= Lenght(ScaledSeg)/NumSample;
        //        if (printDBG)
        //            std::cout<<"Ssize:"<<StepSize<<std::endl;
        Geo::Point2<ScalarType> SampleOrig=ScaledSeg.P(0);
        Geo::Point2<ScalarType> SampleDir=(ScaledSeg.P(1)-ScaledSeg.P(0));
        SampleDir.Normalize();
        for (int i=0;i<NumSample;i++)
        {
            ScalarType DistSample=((ScalarType)i*StepSize);
            Geo::Point2<ScalarType> SamplePos=SampleOrig+SampleDir*DistSample;

            int FacesIn;
            Geo::Point3<ScalarType> BaryCoords;
            bool IsInside=Index2D.FirstTrianglesOverPoint(VertPosUV,Faces,SamplePos,FacesIn,BaryCoords);

            if (IsInside)
            {
                Geo::Point3<ScalarType> Pos3D=InterpolatePosTriMesh(VertPos3D,Faces,FacesIn,BaryCoords);
                SampledPos3D.push_back(Pos3D);
            }
        }
        if (SampledPos3D.size()<2)return false;

        LenghtCurv=0;
        LenghtStraight=0;
        for (int i=0;i<SampledPos3D.size()-1;i++)
        {
            Geo::Point3<ScalarType> P0=SampledPos3D[i];
            Geo::Point3<ScalarType> P1=SampledPos3D[i+1];
            LenghtCurv+=(P0-P1).Norm();
        }
        LenghtStraight=(SampledPos3D[0]-SampledPos3D.back()).Norm();
        return true;
    }

    enum PriorityType{PT_Lenght,PT_Field};


    static ScalarType LengthDifferencePriority(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                               const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                               const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                               const std::vector<std::vector<int> > &Faces,
                                               const std::vector<Geo::Segment2<ScalarType> > &SegmentsGroup,
                                               bool printDBG=false)
    {
        ScalarType CurrGroupDiff=0;
        int num=0;
        for (size_t j=0;j<SegmentsGroup.size();j++)
        {
            ScalarType LenghtCurv,LenghtStraight;
            Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroup[j];
            std::vector<Geo::Point3<ScalarType> > SampledPos3D;
            bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
                                      TriIndex2D,LenghtCurv,LenghtStraight,
                                      SampledPos3D,10,printDBG);
            //            if (printDBG)
            //            {
            //                std::cout<<"L Strg:"<<LenghtStraight<<std::endl;
            //                std::cout<<"L Curv:"<<LenghtCurv<<std::endl;
            //            }
            if(!sampled)continue;
            num++;

            LenghtCurv=std::max(LenghtCurv,LenghtStraight);
            CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
        }

        //priority is inverse of the difference
        return (-CurrGroupDiff);
    }

    static ScalarType CurvaturePriority(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                        const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                        const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                        const std::vector<std::vector<int> > &Faces,
                                        const std::vector<Geo::Segment2<ScalarType> > &SegmentsGroup,
                                        bool printDBG=false)
    {
        //            ScalarType CurrGroupDiff=0;
        //            int num=0;
        //            for (size_t j=0;j<SegmentsGroup.size();j++)
        //            {
        //                ScalarType LenghtCurv,LenghtStraight;
        //                Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroup[j];
        //                std::vector<Geo::Point3<ScalarType> > SampledPos3D;
        //                bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
        //                                          TriIndex2D,LenghtCurv,LenghtStraight,
        //                                          SampledPos3D,10,printDBG);
        //                //            if (printDBG)
        //                //            {
        //                //                std::cout<<"L Strg:"<<LenghtStraight<<std::endl;
        //                //                std::cout<<"L Curv:"<<LenghtCurv<<std::endl;
        //                //            }
        //                if(!sampled)continue;
        //                num++;

        //                LenghtCurv=std::max(LenghtCurv,LenghtStraight);
        //                CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
        //            }

        //            //priority is inverse of the difference
        //            return (-CurrGroupDiff);
    }

    static void SampleSegByInterpolate(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                       const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                       const std::vector<std::vector<int> > &Faces,
                                       const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                                       const std::vector<int> &CornersIDX,
                                       const ScalarType StepSize,
                                       //PriorityType PType,
                                       std::vector<Geo::Segment2<ScalarType> > &SelectedSeg,
                                       bool printDBG=false )
    {
        SelectedSeg.clear();

        //initialize the grid
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        std::vector<std::vector<Geo::Segment2<ScalarType> > > SegmentsSide;
        std::vector<std::vector<Geo::Segment2<ScalarType> > > SegmentsGroups;

        if (CornersIDX.size()<=1)
        {
            //std::cout<<"A 0"<<std::endl;
            SampleSegGroupsNoCorners(VertPosUV,Faces,StepSize,TriIndex2D,SegmentsGroups);
            //std::cout<<"A 1"<<std::endl;

        }
        if ((CornersIDX.size()==2))
        {
            //std::cout<<"B"<<std::endl;
            SampleSegGroupsTwoCorners(VertPosUV,Faces,CornersIDX,StepSize,TriIndex2D,SegmentsGroups);
        }
        if (CornersIDX.size()>2)
        {
            //std::cout<<"C"<<std::endl;
            SampleSegGroups(VertPosUV,Faces,CornersIDX,StepSize,SegmentsSide,SegmentsGroups);
        }


        //then check the priority for each group
        int chosenGroup=-1;
        ScalarType BestPrio=-std::numeric_limits<ScalarType>::max();
        //std::cout<<"Test"<<BestPrio<<std::endl;
        for (size_t i=0;i<SegmentsGroups.size();i++)
        {
            if (SegmentsGroups[i].size()==0)continue;
            ScalarType CurrPrio=LengthDifferencePriority(VertPos3D,VertPosUV,TriIndex2D,Faces,SegmentsGroups[i],printDBG);
            //            if (printDBG)
            //            {std::cout<<"Group:"<<i<<" priority "<<CurrPrio<<std::endl;}
            if (CurrPrio>BestPrio)
            {
                BestPrio=CurrPrio;
                chosenGroup=i;
            }
        }
        //        if (chosenGroup==-1)
        //            chosenGroup=0;

        assert(chosenGroup>=0);
        assert(chosenGroup<SegmentsGroups.size());
        SelectedSeg=SegmentsGroups[chosenGroup];
    }

    //END LAST VERSION


    //    static bool SampleSegment(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                              const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                              const std::vector<std::vector<int> > &Faces,
    //                              const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
    //                              const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
    //                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                              const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                              const Geo::Point2<ScalarType> &StartingPos,
    //                              const Geo::Point2<ScalarType> &StartingDir,
    //                              Geo::Segment2<ScalarType>  &CandidateSegUV,
    //                              ScalarType &CandidateSegPriority,
    //                              std::vector<Geo::Point3<ScalarType> > &SampledPos3D)
    //    {
    //        SampledPos3D.clear();

    //        Geo::Point2<ScalarType> TestP0=StartingPos;
    //        Geo::Point2<ScalarType> MovDir=StartingDir;
    //        MovDir.Normalize();
    //        ScalarType MovL=SegIndex2D.bbox.Diag();
    //        MovDir=MovDir*MovL;

    //        Geo::Point2<ScalarType> EndPos0;
    //        int IntSegIdx0;
    //        bool HasInt0=SegIndex2D.FirstInteresect(BorderSeg,TestP0,MovDir,IntSegIdx0,EndPos0);
    //        assert(HasInt0);

    //        Geo::Point2<ScalarType> EndPos1;
    //        int IntSegIdx1;
    //        bool HasInt1=SegIndex2D.FirstInteresect(BorderSeg,TestP0,-MovDir,IntSegIdx1,EndPos1);
    //        assert(HasInt1);

    //        assert(EndPos0!=EndPos1);

    //        CandidateSegUV=Geo::Segment2<ScalarType>(EndPos0,EndPos1);

    //        //scala a bit to be sure to split the triangles
    //        Geo::Scale<ScalarType>(CandidateSegUV,(ScalarType)1.01);

    //        ScalarType LenghtCurv,LenghtStraight;
    //        bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
    //                                  Index2D,LenghtCurv,LenghtStraight,
    //                                  SampledPos3D);
    //        assert(sampled);
    //        assert(LenghtCurv>=LenghtStraight);
    //        CandidateSegPriority=-(LenghtCurv-LenghtStraight)/LenghtStraight;

    //        return true;
    //    }


    //    static void InitBorderSearch(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                 const std::vector<std::vector<int> > &Faces,
    //                                 std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
    //                                 Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    //    {
    //        BorderSeg.clear();
    //        //initialize the grid with borders
    //        std::vector<std::pair<int,int> > BorderE;
    //        Geo::getBorderEdges(Faces,BorderE);

    //        for (size_t i=0;i<BorderE.size();i++)
    //        {
    //            int IndexV0=BorderE[i].first;
    //            int IndexV1=BorderE[i].second;
    //            assert(IndexV0>=0);
    //            assert(IndexV1>=0);
    //            assert(IndexV0<VertPosUV.size());
    //            assert(IndexV1<VertPosUV.size());
    //            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
    //            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
    //            BorderSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
    //        }
    //        SegIndex2D.Init(BorderSeg);
    //    }

    //    static void FindRulingCandidates(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                     const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                     const std::vector<std::vector<int> > &Faces,
    //                                     const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                     ScalarType SampleStep,
    //                                     std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
    //                                     std::vector<std::vector<Geo::Point3<ScalarType> > > &PolyLines3D,
    //                                     std::vector<ScalarType> &CandidateSegPriority)
    //    {
    //        int MinSample=20;
    //        ScalarType AdgEdgeL=AvgEdgeLen<ScalarType>(VertPos3D,Faces);
    //        int StepSample=floor(0.5+(SampleStep/(0.86602540378* AdgEdgeL)));
    //        StepSample=std::max(StepSample,1);
    //        //std::cout<<"Sample:"<<StepSample<<std::endl;
    //        //sample faces
    //        std::vector<int> SelectedF;
    //        Geo::MeshSampling<ScalarType>::SampleFaces(Faces,StepSample,SelectedF);
    //        if (SelectedF.size()<MinSample)
    //        {
    //            for (size_t i=0;i<Faces.size();i++)
    //                SelectedF.push_back(i);
    //        }
    //        //then initialize the grid
    //        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
    //        TriIndex2D.Init(VertPosUV,Faces);

    //        CandidateSegUV.clear();
    //        CandidateSegPriority.clear();
    //        PolyLines3D.clear();

    //        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
    //        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
    //        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

    //        //sample segments
    //        for (size_t i=0;i<SelectedF.size();i++)
    //        {
    //            int SampledF=SelectedF[i];
    //            assert(SampledF>=0);
    //            assert(SampledF<Faces.size());
    //            int indexV0=Faces[SampledF][0];
    //            int indexV1=Faces[SampledF][1];
    //            int indexV2=Faces[SampledF][2];

    //            assert(indexV0>=0);
    //            assert(indexV0<VertPosUV.size());
    //            Geo::Point2<ScalarType> P0=VertPosUV[indexV0];

    //            assert(indexV1>=0);
    //            assert(indexV1<VertPosUV.size());
    //            Geo::Point2<ScalarType> P1=VertPosUV[indexV1];

    //            assert(indexV2>=0);
    //            assert(indexV2<VertPosUV.size());
    //            Geo::Point2<ScalarType> P2=VertPosUV[indexV2];

    //            Geo::Point2<ScalarType> baryF=(P0+P1+P2)/3;
    //            Geo::Point3<ScalarType> DirSample3D0=FaceCurvUV[SampledF].D[0];
    //            Geo::Point3<ScalarType> DirSample3D1=FaceCurvUV[SampledF].D[1];

    //            Geo::Point2<ScalarType> DirSampleUV_0(DirSample3D0.X,DirSample3D0.Y);
    //            Geo::Point2<ScalarType> DirSampleUV_1(DirSample3D1.X,DirSample3D1.Y);

    //            Geo::Segment2<ScalarType> Seg0,Seg1;
    //            ScalarType Prio0,Prio1;

    //            std::vector<Geo::Point3<ScalarType> > CurrPoly0;
    //            bool has_sampled0=SampleSegment(VertPos3D, VertPosUV,Faces,TriIndex2D,
    //                                            BorderSeg,SegIndex2D,FaceCurvUV,baryF,
    //                                            DirSampleUV_0,Seg0,Prio0,CurrPoly0);
    //            if (has_sampled0)
    //            {
    //                CandidateSegUV.push_back(Seg0);
    //                CandidateSegPriority.push_back(Prio0);
    //                PolyLines3D.push_back(CurrPoly0);
    //            }

    //            std::vector<Geo::Point3<ScalarType> > CurrPoly1;
    //            bool has_sampled1=SampleSegment(VertPos3D, VertPosUV,Faces,TriIndex2D,
    //                                            BorderSeg,SegIndex2D,FaceCurvUV,baryF,
    //                                            DirSampleUV_1,Seg1,Prio1,CurrPoly1);
    //            if (has_sampled1)
    //            {
    //                CandidateSegUV.push_back(Seg1);
    //                CandidateSegPriority.push_back(Prio1);
    //                PolyLines3D.push_back(CurrPoly1);
    //            }
    //        }
    //    }

    //    static bool Collide(const Geo::Segment2<ScalarType> &Seg0,
    //                        const Geo::Segment2<ScalarType> &Seg1,
    //                        const ScalarType &MinDist)
    //    {

    //        Geo::Point2<ScalarType> p0,p1;
    //        ScalarType Dist=ClosestPoint(Seg0,Seg1,p0,p1);
    //        return(Dist<MinDist);
    //    }

    //    static void AddCandidatesByPriority(const std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
    //                                        const std::vector<ScalarType> &CandidateSegPriority,
    //                                        std::vector<Geo::Segment2<ScalarType> > &FilteredSeg,
    //                                        ScalarType SampleStep)
    //    {

    //        FilteredSeg.clear();

    //        assert(CandidateSegPriority.size()==CandidateSegUV.size());


    //        std::vector<std::pair<ScalarType,int> > SortedCand;
    //        for (size_t i=0;i<CandidateSegUV.size();i++)
    //            SortedCand.push_back(std::pair<ScalarType,int>(CandidateSegPriority[i],i));

    //        std::sort(SortedCand.begin(),SortedCand.end());
    //        std::reverse(SortedCand.begin(),SortedCand.end());
    //        for (size_t i=0;i<SortedCand.size();i++)
    //        {
    //            int IndexSeg=SortedCand[i].second;
    //            assert(IndexSeg>=0);
    //            assert(IndexSeg<CandidateSegUV.size());
    //            Geo::Segment2<ScalarType> CurrSeg=CandidateSegUV[IndexSeg];

    //            //bool intersect_prev=false;
    //            bool close_prev=false;
    //            //check if intersect some of previously inserted
    //            for (size_t j=0;j<FilteredSeg.size();j++)
    //            {
    //                Geo::Segment2<ScalarType> TestSeg=FilteredSeg[j];

    //                close_prev|=Collide(CurrSeg,TestSeg,SampleStep);
    //                if (close_prev)break;
    //            }
    //            if (!close_prev)
    //                FilteredSeg.push_back(CurrSeg);
    //        }
    //    }

    //    static void SampleRulingGreedy(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                   const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                   const std::vector<std::vector<int> > &Connectivity,
    //                                   const std::vector<Field::CrossF<ScalarType> > &CrossUV,
    //                                   const ScalarType StepSize,
    //                                   std::vector<Geo::Segment2<ScalarType> > &SelectedSeg,
    //                                   std::string SavePath=std::string())
    //    {
    //        //compute the bounding box
    //        Geo::Box2<ScalarType> MeshBB;
    //        MeshBB.Init(VertPosUV);
    //        //find candidates
    //        std::vector<Geo::Segment2<ScalarType> > CandidateSegUV;
    //        std::vector<ScalarType> CandidateSegPriority;
    //        //std::vector<Geo::Segment2<ScalarType> > SampledSeg;
    //        std::vector<std::vector<Geo::Point3<ScalarType> > > PolyLines3D;

    //        FindRulingCandidates(VertPos3D,VertPosUV,Connectivity,CrossUV,StepSize,
    //                             CandidateSegUV,PolyLines3D,CandidateSegPriority);

    //        if (!SavePath.empty())
    //        {
    //            SaveCandidates(SavePath,CandidateSegUV,PolyLines3D,CandidateSegPriority,StepSize);
    //        }

    //        assert(CandidateSegUV.size()==CandidateSegPriority.size());
    //        assert(CandidateSegUV.size()>=3);

    //        //std::cout<<"Sampled "<<CandidateSegUV.size()<<" candidates"<<std::endl;

    //        //add one by one by priority
    //        //std::vector<Geo::Segment2<ScalarType> > FilteredSeg;
    //        AddCandidatesByPriority(CandidateSegUV,CandidateSegPriority,SelectedSeg,StepSize);

    //    }

    //    static Geo::Segment2<ScalarType> GetSegmentSide(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                                    const std::vector<int> &CornersIDX,
    //                                                    const int IndexSide)
    //    {
    //        assert(IndexSide>=0);
    //        assert(IndexSide<CornersIDX.size());
    //        int NumSides=CornersIDX.size();
    //        int C0=CornersIDX[IndexSide];
    //        int C1=CornersIDX[(IndexSide+1)%NumSides];
    //        Geo::Point2<ScalarType> P0=VertPosUV[C0];
    //        Geo::Point2<ScalarType> P1=VertPosUV[C1];
    //        Geo::Segment2<ScalarType> SideSeg(P0,P1);
    //        return SideSeg;
    //    }

    //    static Geo::Segment2<ScalarType> GetSegmentVert(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                                    const std::vector<int> &CornersIDX,
    //                                                    const int IndexCorn)
    //    {
    //        assert(IndexCorn>=0);
    //        assert(IndexCorn<CornersIDX.size());
    //        int NumSides=CornersIDX.size();
    //        int C0=CornersIDX[(IndexCorn+NumSides-1)%NumSides];
    //        int C1=CornersIDX[(IndexCorn+1)%NumSides];
    //        Geo::Point2<ScalarType> P0=VertPosUV[C0];
    //        Geo::Point2<ScalarType> P1=VertPosUV[C1];

    //        //move on the vertex
    //        //        Geo::Point2<ScalarType> Dir=P0-P1;
    //        //        ScalarType L=Dir.Norm();
    //        //        Dir.Normalize();

    //        //        int C=CornersIDX[IndexCorn];
    //        //        Geo::Point2<ScalarType> P=VertPosUV[C];
    //        //        P0=P+Dir*L;
    //        //        P1=P-Dir*L;
    //        Geo::Segment2<ScalarType> SideSeg(P0,P1);
    //        return SideSeg;
    //    }


    //    static void FindSubSegments(const Geo::Segment2<ScalarType> &seg0,
    //                                const Geo::Segment2<ScalarType> &seg1,
    //                                const ScalarType MaxL,
    //                                const int num_steps,
    //                                const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
    //                                const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                                std::vector<Geo::Segment2<ScalarType> > &SampledSeg)
    //    {
    //        SampledSeg.clear();
    //        ScalarType StepW=((ScalarType)1)/((ScalarType)(num_steps));
    //        ScalarType CurrW=StepW/2;

    //        assert(seg0.P(0)!=seg0.P(1));
    //        assert(seg1.P(0)!=seg1.P(1));

    //        assert(seg0.P(0)!=seg1.P(0));
    //        assert(seg0.P(0)!=seg1.P(1));

    //        assert(seg0.P(1)!=seg1.P(0));
    //        assert(seg0.P(1)!=seg1.P(1));

    //        Geo::Point2<ScalarType> MidP0=seg0.P(0)*0.5+seg0.P(1)*0.5;
    //        Geo::Point2<ScalarType> Dir0=seg0.P(0)-seg0.P(1);
    //        Dir0.Normalize();

    //        Geo::Point2<ScalarType> MidP1=seg1.P(0)*0.5+seg1.P(1)*0.5;
    //        Geo::Point2<ScalarType> Dir1=seg1.P(0)-seg1.P(1);
    //        Dir1.Normalize();
    //        if (Geo::Dot(Dir0,Dir1)<0)Dir1=-Dir1;

    //        //std::cout<<"num_steps:"<<num_steps<<std::endl;
    //        //
    //        for (int i=0;i<num_steps;i++)
    //        {
    //            //std::cout<<"currW:"<<CurrW<<std::endl;
    //            Geo::Point2<ScalarType> MidPInt=MidP0*(CurrW)+MidP1*(1-CurrW);
    //            Geo::Point2<ScalarType> D=Dir0*(CurrW)+Dir1*(1-CurrW);
    //            D.Normalize();
    //            Geo::Point2<ScalarType> D0=D;
    //            Geo::Point2<ScalarType> D1=-D;

    //            Geo::Point2<ScalarType> D0_Scal=D0*MaxL;
    //            Geo::Point2<ScalarType> D1_Scal=D1*MaxL;

    //            CurrW+=StepW;

    //            int FirstIntSegIdx;
    //            Geo::Point2<ScalarType> EndSeg0;
    //            bool found0=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,D0_Scal,FirstIntSegIdx,EndSeg0);
    //            //if (!found)continue;

    //            Geo::Point2<ScalarType> EndSeg1;
    //            bool found1=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,D1_Scal,FirstIntSegIdx,EndSeg1);

    //            if ((found0)&&(!found1))
    //            {
    //                Geo::Point2<ScalarType> StartP=EndSeg0+D0_Scal*0.01;
    //                found1=SegIndex2D.FirstInteresect(BorderSeg,StartP,D0_Scal,FirstIntSegIdx,EndSeg1);
    //            }

    //            if ((!found0)&&(found1))
    //            {
    //                Geo::Point2<ScalarType> StartP=EndSeg1+D1_Scal*0.01;
    //                found0=SegIndex2D.FirstInteresect(BorderSeg,StartP,D1_Scal,FirstIntSegIdx,EndSeg0);
    //            }

    //            if ((!found0)||(!found1))continue;

    //            Geo::Segment2<ScalarType> CurrSampledSeg(EndSeg0,EndSeg1);

    //            //make slighly bigger to intersect borders
    //            Geo::Scale(CurrSampledSeg,1.01);

    //            //check if intersect with others
    //            bool has_intersect=false;
    //            for (size_t i=0;i<SampledSeg.size();i++)
    //            {
    //                ScalarType lambda;
    //                if (Geo::Intersect(SampledSeg[i],CurrSampledSeg,lambda))
    //                {
    //                    has_intersect=true;
    //                    break;
    //                }
    //            }
    //            if (!has_intersect)
    //                SampledSeg.push_back(CurrSampledSeg);


    //        }
    //    }


    //    static void SampleSequenceRegularly(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                        const std::vector<int> &SubSeq,const int NumSteps,
    //                                        std::vector<Geo::Point2<ScalarType> > &SampledPos)
    //    {
    //        assert(SubSeq.size()>=2);
    //        ScalarType TotL=0;
    //        assert(SubSeq.size()>=2);
    //        std::vector<ScalarType> U(SubSeq.size(),0);

    //        for (int i=0;i<(int)SubSeq.size()-1;i++)
    //        {
    //            U[i]=TotL;
    //            int IndexV0=SubSeq[i];
    //            int IndexV1=SubSeq[i+1];
    //            Geo::Point2<ScalarType> UV0=VertPosUV[IndexV0];
    //            Geo::Point2<ScalarType> UV1=VertPosUV[IndexV1];
    //            TotL+=(UV0-UV1).Norm();
    //        }
    //        U.back()=TotL;


    //        ScalarType LInterval=TotL/NumSteps;

    //        for (size_t s=0;s<NumSteps;s++)
    //        {

    //            ScalarType CurrInt=(s*LInterval)+LInterval/2;
    //            if (CurrInt>TotL)continue;
    //            for (int i=0;i<(int)U.size()-1;i++)
    //            {
    //                ScalarType U0=U[i];
    //                ScalarType U1=U[i+1];

    //                if ((U0<CurrInt)&&(U1>CurrInt))
    //                {
    //                    ScalarType alpha=(CurrInt-U0)/(U1-U0);
    //                    assert(alpha>=0);
    //                    assert(alpha<=1);
    //                    int IndexV0=SubSeq[i];
    //                    int IndexV1=SubSeq[i+1];
    //                    Geo::Point2<ScalarType> UV0=VertPosUV[IndexV0];
    //                    Geo::Point2<ScalarType> UV1=VertPosUV[IndexV1];
    //                    Geo::Point2<ScalarType> IntPos=UV0*(1-alpha)+UV1*alpha;
    //                    SampledPos.push_back(IntPos);
    //                }
    //            }
    //        }
    //    }

    //    static void SampleBorderBetween(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                    const std::vector<std::vector<int> > &Faces,
    //                                    const int C0,const int C1, const int NumSteps,
    //                                    std::vector<Geo::Point2<ScalarType> > &SampledPos)
    //    {
    //        //std::cout<<"Start"<<std::endl;
    //        //get all border sequence
    //        std::vector<std::vector<int > > BorderVIdx;
    //        getBorderSequncesVert(Faces,BorderVIdx);
    //        assert(BorderVIdx.size()==1);
    //        std::vector<int > BorderSeq=BorderVIdx[0];

    //        //only one border allowed
    //        int startIDX=-1;
    //        for (int i=0;i<(int)BorderSeq.size();i++)
    //        {
    //            if (BorderSeq[i]!=C0)continue;
    //            startIDX=i;
    //            break;
    //        }
    //        assert(startIDX!=-1);

    //        //reorder from that
    //        std::rotate(BorderSeq.begin(), BorderSeq.begin() + startIDX, BorderSeq.end());

    //        //then collect the subsequence
    //        assert(BorderSeq[0]==C0);
    //        std::vector<int > SubSequence;
    //        for (size_t i=0;i<BorderSeq.size();i++)
    //        {
    //            SubSequence.push_back(BorderSeq[i]);
    //            if (BorderSeq[i]==C1)break;
    //        }
    //        assert(SubSequence.back()==C1);

    //        //then sample points
    //        //std::cout<<"A"<<std::endl;
    //        SampleSequenceRegularly(VertPosUV,SubSequence,NumSteps,SampledPos);
    //        //std::cout<<"End"<<std::endl;

    //        //std::cout<<"B"<<std::endl;
    //    }



    //    //    static void FilterIntersect(std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    //    //    {
    //    //        std::vector<Geo::Segment2<ScalarType> > CandidateSegFinal;

    //    //        for (size_t i=0;i<CandidateSeg.size();i++)
    //    //        {
    //    //            bool has_intersect=false;
    //    //            for (size_t j=0;j<CandidateSegFinal.size();j++)
    //    //            {
    //    //                ScalarType lambda;
    //    //                if (Geo::Intersect(CandidateSeg[i],CandidateSegFinal[j],lambda))
    //    //                {
    //    //                    has_intersect=true;
    //    //                    break;
    //    //                }
    //    //            }
    //    //            if (!has_intersect)
    //    //                CandidateSegFinal.push_back(CandidateSeg[i]);
    //    //        }
    //    //        CandidateSeg=CandidateSegFinal;
    //    //    }

    //    static void SideToSideSegs(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                               const std::vector<std::vector<int> > &Faces,
    //                               const std::vector<int> &CornersIDX,
    //                               const int S0,const int S1,
    //                               const ScalarType StepSize,
    //                               std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    //    {
    //        assert(S0!=S1);
    //        assert(S0>=0);
    //        assert(S1>=0);
    //        assert(S0<CornersIDX.size());
    //        assert(S1<CornersIDX.size());

    //        int NumSides=CornersIDX.size();

    //        int C0_S0=CornersIDX[S0];
    //        int C1_S0=CornersIDX[(S0+1)%NumSides];

    //        int C0_S1=CornersIDX[S1];
    //        int C1_S1=CornersIDX[(S1+1)%NumSides];

    //        ScalarType L0=(VertPosUV[C1_S0]-VertPosUV[C0_S1]).Norm();
    //        ScalarType L1=(VertPosUV[C1_S1]-VertPosUV[C0_S0]).Norm();
    //        ScalarType AvgL=(L0+L1)/2;
    //        int NumSteps=floor(0.5+AvgL/StepSize);
    //        NumSteps=std::max(NumSteps,3);

    //        //need to tune the step number
    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide0;
    //        SampleBorderBetween(VertPosUV,Faces,C1_S0,C0_S1, NumSteps,SampledPosSide0);

    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide1;
    //        SampleBorderBetween(VertPosUV,Faces,C1_S1,C0_S0, NumSteps,SampledPosSide1);

    //        std::reverse(SampledPosSide1.begin(),SampledPosSide1.end());

    //        assert(SampledPosSide0.size()==SampledPosSide1.size());

    //        CandidateSeg.clear();
    //        for (size_t i=0;i<SampledPosSide0.size();i++)
    //        {
    //            Geo::Segment2<ScalarType> TestS(SampledPosSide0[i],SampledPosSide1[i]);
    //            CandidateSeg.push_back(TestS);
    //        }
    //        SplitSegBoundary(VertPosUV,Faces,CandidateSeg);

    //        //FilterIntersect(CandidateSeg);

    //        for (size_t i=0;i<CandidateSeg.size();i++)
    //            Geo::Scale(CandidateSeg[i],1.0001);
    //    }

    //    static void SplitSegBoundary(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                 const std::vector<std::vector<int> > &Faces,
    //                                 std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    //    {
    //        //initialize search data structures
    //        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
    //        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
    //        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

    //        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
    //        TriIndex2D.Init(VertPosUV,Faces);

    //        std::vector<Geo::Segment2<ScalarType> > FinalSeg;
    //        for (size_t i=0;i<CandidateSeg.size();i++)
    //        {
    //            Geo::Segment2<ScalarType> test_seg=CandidateSeg[i];
    //            Geo::Point2<ScalarType> P0=test_seg.P(0);
    //            Geo::Scale(test_seg,1.01);

    //            std::vector<int> IntSegIdx;
    //            std::vector<Geo::Point2<ScalarType> > IntSegPos;
    //            SegIndex2D.InteresectSeg(BorderSeg,test_seg,IntSegIdx,IntSegPos);

    //            //then sort from forst to last
    //            //std::cout<<"Int size:"<<IntSegPos.size()<<std::endl;

    //            assert(IntSegPos.size()>=2);

    //            std::vector<std::pair<ScalarType,Geo::Point2<ScalarType> > > DistPos;
    //            for (size_t j=0;j<IntSegPos.size();j++)
    //            {
    //                ScalarType Dist=(P0-IntSegPos[j]).Norm();
    //                DistPos.push_back(std::pair<ScalarType,Geo::Point2<ScalarType> >(Dist,IntSegPos[j]));
    //            }
    //            std::sort(DistPos.begin(),DistPos.end());

    //            for (size_t j=0;j<DistPos.size()-1;j++)
    //            {

    //                Geo::Point2<ScalarType> P0=DistPos[j].second;
    //                Geo::Point2<ScalarType> P1=DistPos[j+1].second;
    //                Geo::Point2<ScalarType> AvgPos=(P0+P1)/2;
    //                int FacesIn;
    //                Geo::Point3<ScalarType> BaryCoords;
    //                bool IsInAvg=TriIndex2D.FirstTrianglesOverPoint(VertPosUV,Faces,AvgPos,FacesIn,BaryCoords);

    //                if (IsInAvg)
    //                    FinalSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
    //            }
    //        }
    //        //std::cout<<"Num Fin Seg:"<<FinalSeg.size()<<std::endl;
    //        CandidateSeg=FinalSeg;
    //    }

    //    static void SideToVertSegs(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                               const std::vector<std::vector<int> > &Faces,
    //                               const std::vector<int> &CornersIDX,
    //                               const int IndexS,const int IndexV,
    //                               const ScalarType StepSize,
    //                               std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    //    {

    //        assert(IndexS>=0);
    //        assert(IndexV>=0);
    //        assert(IndexS<CornersIDX.size());
    //        assert(IndexV<CornersIDX.size());

    //        int NumSides=CornersIDX.size();

    //        int C0_Side=CornersIDX[IndexS];
    //        int C1_Side=CornersIDX[(IndexS+1)%NumSides];
    //        int C_Vert=CornersIDX[IndexV];

    //        assert(C0_Side!=IndexV);
    //        assert(C1_Side!=IndexV);

    //        ScalarType L0=(VertPosUV[C0_Side]-VertPosUV[C_Vert]).Norm();
    //        ScalarType L1=(VertPosUV[C1_Side]-VertPosUV[C_Vert]).Norm();
    //        ScalarType AvgL=(L0+L1)/2;
    //        int NumSteps=floor(0.5+AvgL/StepSize);
    //        NumSteps=std::max(NumSteps,3);


    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide1;
    //        SampleBorderBetween(VertPosUV,Faces,C1_Side,C_Vert, 20,SampledPosSide1);

    //        //need to tune the step number
    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide0;
    //        SampleBorderBetween(VertPosUV,Faces,C_Vert,C0_Side,20,SampledPosSide0);

    //        std::reverse(SampledPosSide1.begin(),SampledPosSide1.end());

    //        assert(SampledPosSide0.size()==SampledPosSide1.size());

    //        CandidateSeg.clear();
    //        for (size_t i=0;i<SampledPosSide0.size();i++)
    //        {
    //            Geo::Segment2<ScalarType> TestS(SampledPosSide0[i],SampledPosSide1[i]);
    //            CandidateSeg.push_back(TestS);
    //        }
    //        SplitSegBoundary(VertPosUV,Faces,CandidateSeg);

    //        //FilterIntersect(CandidateSeg);

    //        for (size_t i=0;i<CandidateSeg.size();i++)
    //            Geo::Scale(CandidateSeg[i],1.0001);
    //    }

    //    //    static void VertToVertSegs(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //    //                               const std::vector<std::vector<int> > &Faces,
    //    //                               const std::vector<int> &CornersIDX,
    //    //                               const int IndexV0,const int IndexV1,
    //    //                               const ScalarType StepSize,
    //    //                               std::vector<Geo::Segment2<ScalarType> > &CandidateSeg)
    //    //    {
    //    //        assert(IndexV0>=0);
    //    //        assert(IndexV1>=0);
    //    //        assert(IndexV0<CornersIDX.size());
    //    //        assert(IndexV1<CornersIDX.size());
    //    //        assert(IndexV0!=IndexV1);

    //    //        int NumSides=CornersIDX.size();


    //    //        //need to tune the step number
    //    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide0;
    //    //        SampleBorderBetween(VertPosUV,Faces,C0_Side,IndexV, 8,SampledPosSide0);

    //    //        std::vector<Geo::Point2<ScalarType> > SampledPosSide1;
    //    //        SampleBorderBetween(VertPosUV,Faces,C1_Side,IndexV, 8,SampledPosSide1);

    //    //        std::reverse(SampledPosSide1.begin(),SampledPosSide1.end());

    //    //        assert(SampledPosSide0.size()==SampledPosSide1.size());

    //    //        CandidateSeg.clear();
    //    //        for (size_t i=0;i<SampledPosSide0.size();i++)
    //    //        {
    //    //            CandidateSeg.push_back(SampledPosSide0[i],SampledPosSide1[i]);
    //    //    }

    //    //    static void SampleRulingSides(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //    //                                  const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //    //                                  const std::vector<std::vector<int> > &Faces,
    //    //                                  const std::vector<Field::CrossF<ScalarType> > &CrossUV,
    //    //                                  const std::vector<int> &CornersIDX,
    //    //                                  const ScalarType StepSize,
    //    //                                  std::vector<Geo::Segment2<ScalarType> > &SelectedSeg)
    //    //    {
    //    //        //std::cout<<"There are "<<CornersIDX.size()<<" corners"<<std::endl;

    //    //        //initialize search structures
    //    //        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
    //    //        TriIndex2D.Init(VertPosUV,Faces);

    //    //        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
    //    //        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
    //    //        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

    //    //        //all possible sets of segments
    //    //        std::vector<std::vector<Geo::Segment2<ScalarType> > > SegmentsGroups;
    //    //        std::set<std::pair<int,int> > SideToSideSet;
    //    //        std::set<std::pair<int,int> > SideToVertSet;

    //    //        //even only add side to side
    //    //        //        if ((CornersIDX.size()%2)==0)
    //    //        //        {
    //    //        for (int i=0;i<CornersIDX.size();i++)
    //    //            for (int j=0;j<CornersIDX.size();j++)
    //    //            {
    //    //                int Diff0=fabs(i-j);
    //    //                int L=CornersIDX.size();
    //    //                int Diff=std::min(Diff0,L-Diff0);
    //    //                if (Diff<2)continue;
    //    //                std::pair<int,int> Key(std::min(i,j),std::max(i,j));
    //    //                SideToSideSet.insert(Key);
    //    //            }
    //    //        //        }

    //    //        std::vector<std::pair<int,int> > SideToSide(SideToSideSet.begin(),SideToSideSet.end());
    //    //        //        for (size_t i=0;i<SideToSide.size();i++)
    //    //        //            std::cout<<SideToSide[i].first<<","<<SideToSide[i].second<<std::endl;

    //    //        //odd add side to side and side to vert
    //    //        if ((CornersIDX.size()%2)==1)
    //    //        {
    //    //            for (int i=0;i<CornersIDX.size();i++)
    //    //            {
    //    //                int L=CornersIDX.size();
    //    //                int index0=i;
    //    //                int index1=(index0+CornersIDX.size()/2+1);
    //    //                index1=index1 % L;
    //    //                std::pair<int,int> Key(index0,index1);
    //    //                SideToVertSet.insert(Key);
    //    //            }
    //    //        }

    //    //        std::vector<std::pair<int,int> > SideToVert(SideToVertSet.begin(),SideToVertSet.end());
    //    //        //        for (size_t i=0;i<SideToVertSet.size();i++)
    //    //        //            std::cout<<SideToVert[i].first<<","<<SideToVert[i].second<<std::endl;


    //    //        Geo::Box2<ScalarType> MeshBB;
    //    //        MeshBB.Init(VertPosUV);
    //    //        ScalarType SegL=MeshBB.Diag();
    //    //        for (size_t i=0;i<SideToSide.size();i++)
    //    //        {
    //    //            int IndexS0=SideToSide[i].first;
    //    //            int IndexS1=SideToSide[i].second;
    //    //            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS0);
    //    //            Geo::Segment2<ScalarType> S1=GetSegmentSide(VertPosUV,CornersIDX,IndexS1);

    //    //            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);
    //    //            //minimum 3
    //    //            NumSteps=std::max(NumSteps,3);
    //    //            SegmentsGroups.resize(SegmentsGroups.size()+1);
    //    //            FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
    //    //        }

    //    //        for (size_t i=0;i<SideToVert.size();i++)
    //    //        {
    //    //            int IndexS=SideToVert[i].first;
    //    //            int IndexV=SideToVert[i].second;
    //    //            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS);
    //    //            Geo::Segment2<ScalarType> S1=GetSegmentVert(VertPosUV,CornersIDX,IndexV);

    //    //            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);

    //    //            //minimum 3
    //    //            NumSteps=std::max(NumSteps,3);
    //    //            SegmentsGroups.resize(SegmentsGroups.size()+1);
    //    //            FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
    //    //        }

    //    //        //std::cout<<"There are "<<SegmentsGroups.size()<<" groups"<<std::endl;

    //    //        //then check the priority for each group
    //    //        int chosenGroup=-1;
    //    //        ScalarType MinDiff=std::numeric_limits<ScalarType>::max();
    //    //        for (size_t i=0;i<SegmentsGroups.size();i++)
    //    //        {
    //    //            ScalarType CurrGroupDiff=0;
    //    //            int num=0;
    //    //            for (size_t j=0;j<SegmentsGroups[i].size();j++)
    //    //            {
    //    //                ScalarType LenghtCurv,LenghtStraight;
    //    //                Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroups[i][j];
    //    //                std::vector<Geo::Point3<ScalarType> > SampledPos3D;
    //    //                bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
    //    //                                          TriIndex2D,LenghtCurv,LenghtStraight,
    //    //                                          SampledPos3D,10);
    //    //                //std::cout<<"sampled:"<<SampledPos3D.size()<<std::endl;
    //    //                if(!sampled)continue;
    //    //                num++;
    //    //                //                if ((LenghtCurv+0.0001)<LenghtStraight)
    //    //                //                {
    //    //                //                    std::cout<<"Lenght Curv:"<<LenghtCurv<<std::endl;
    //    //                //                    std::cout<<"Lenght Str:"<<LenghtStraight<<std::endl;
    //    //                //                    assert(0);
    //    //                //                }
    //    //                LenghtCurv=std::max(LenghtCurv,LenghtStraight);
    //    //                CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
    //    //            }

    //    //            CurrGroupDiff/=num;
    //    //            if (CurrGroupDiff<MinDiff)
    //    //            {
    //    //                MinDiff=CurrGroupDiff;
    //    //                chosenGroup=i;
    //    //            }
    //    //        }
    //    //        assert(chosenGroup>=0);
    //    //        assert(chosenGroup<SegmentsGroups.size());
    //    //        SelectedSeg=SegmentsGroups[chosenGroup];
    //    //    }

    //    static void SampleRulingSides(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                  const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                  const std::vector<std::vector<int> > &Faces,
    //                                  const std::vector<Field::CrossF<ScalarType> > &CrossUV,
    //                                  const std::vector<int> &CornersIDX,
    //                                  const ScalarType StepSize,
    //                                  std::vector<Geo::Segment2<ScalarType> > &SelectedSeg)
    //    {
    //        //std::cout<<"There are "<<CornersIDX.size()<<" corners"<<std::endl;
    //        assert(CornersIDX.size()>2);//need to be adressed later

    //        //        //initialize search structures
    //        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
    //        TriIndex2D.Init(VertPosUV,Faces);

    //        //        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
    //        //        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
    //        //        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

    //        //all possible sets of segments
    //        std::vector<std::vector<Geo::Segment2<ScalarType> > > SegmentsGroups;
    //        std::set<std::pair<int,int> > SideToSideSet;
    //        std::set<std::pair<int,int> > SideToVertSet;

    //        //even only add side to side
    //        for (int i=0;i<CornersIDX.size();i++)
    //            for (int j=0;j<CornersIDX.size();j++)
    //            {
    //                int Diff0=fabs(i-j);
    //                int L=CornersIDX.size();
    //                int Diff=std::min(Diff0,L-Diff0);
    //                if (Diff<2)continue;
    //                std::pair<int,int> Key(std::min(i,j),std::max(i,j));
    //                SideToSideSet.insert(Key);
    //            }

    //        std::vector<std::pair<int,int> > SideToSide(SideToSideSet.begin(),SideToSideSet.end());
    //        //        for (size_t i=0;i<SideToSide.size();i++)
    //        //            std::cout<<SideToSide[i].first<<","<<SideToSide[i].second<<std::endl;

    //        //odd add side to side and side to vert
    //        if ((CornersIDX.size()%2)==1)
    //        {
    //            for (int i=0;i<CornersIDX.size();i++)
    //            {
    //                int L=CornersIDX.size();
    //                int index0=i;
    //                int index1=(index0+CornersIDX.size()/2+1);
    //                index1=index1 % L;
    //                std::pair<int,int> Key(index0,index1);
    //                SideToVertSet.insert(Key);
    //            }
    //        }

    //        std::vector<std::pair<int,int> > SideToVert(SideToVertSet.begin(),SideToVertSet.end());
    //        //        for (size_t i=0;i<SideToVertSet.size();i++)
    //        //            std::cout<<SideToVert[i].first<<","<<SideToVert[i].second<<std::endl;


    //        Geo::Box2<ScalarType> MeshBB;
    //        MeshBB.Init(VertPosUV);
    //        ScalarType SegL=MeshBB.Diag();
    //        for (size_t i=0;i<SideToSide.size();i++)
    //        {
    //            int IndexS0=SideToSide[i].first;
    //            int IndexS1=SideToSide[i].second;
    //            //            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS0);
    //            //            Geo::Segment2<ScalarType> S1=GetSegmentSide(VertPosUV,CornersIDX,IndexS1);

    //            //            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);
    //            //            ScalarType L0=
    //            //            //minimum 3
    //            //            NumSteps=std::max(NumSteps,3);
    //            SegmentsGroups.resize(SegmentsGroups.size()+1);
    //            SideToSideSegs(VertPosUV,Faces,CornersIDX,IndexS0,IndexS1,StepSize,SegmentsGroups.back());
    //            //FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
    //        }

    //        for (size_t i=0;i<SideToVert.size();i++)
    //        {
    //            int IndexS=SideToVert[i].first;
    //            int IndexV=SideToVert[i].second;
    //            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS);
    //            Geo::Segment2<ScalarType> S1=GetSegmentVert(VertPosUV,CornersIDX,IndexV);

    //            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);

    //            //minimum 3
    //            NumSteps=std::max(NumSteps,3);
    //            SegmentsGroups.resize(SegmentsGroups.size()+1);
    //            //FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
    //            SideToVertSegs(VertPosUV,Faces,CornersIDX,IndexS,IndexV,NumSteps,SegmentsGroups.back());
    //        }

    //        //std::cout<<"There are "<<SegmentsGroups.size()<<" groups"<<std::endl;

    //        //then check the priority for each group
    //        int chosenGroup=-1;
    //        ScalarType MinDiff=std::numeric_limits<ScalarType>::max();
    //        for (size_t i=0;i<SegmentsGroups.size();i++)
    //        {
    //            ScalarType CurrGroupDiff=0;
    //            int num=0;
    //            for (size_t j=0;j<SegmentsGroups[i].size();j++)
    //            {
    //                ScalarType LenghtCurv,LenghtStraight;
    //                Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroups[i][j];
    //                std::vector<Geo::Point3<ScalarType> > SampledPos3D;
    //                bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
    //                                          TriIndex2D,LenghtCurv,LenghtStraight,
    //                                          SampledPos3D,10);
    //                //std::cout<<"sampled:"<<SampledPos3D.size()<<std::endl;
    //                if(!sampled)continue;
    //                num++;
    //                //                if ((LenghtCurv+0.0001)<LenghtStraight)
    //                //                {
    //                //                    std::cout<<"Lenght Curv:"<<LenghtCurv<<std::endl;
    //                //                    std::cout<<"Lenght Str:"<<LenghtStraight<<std::endl;
    //                //                    assert(0);
    //                //                }
    //                LenghtCurv=std::max(LenghtCurv,LenghtStraight);
    //                CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
    //            }

    //            CurrGroupDiff/=num;
    //            if (CurrGroupDiff<MinDiff)
    //            {
    //                MinDiff=CurrGroupDiff;
    //                chosenGroup=i;
    //            }
    //        }
    //        assert(chosenGroup>=0);
    //        assert(chosenGroup<SegmentsGroups.size());
    //        SelectedSeg=SegmentsGroups[chosenGroup];
    //    }
    //public:

    //enum RefineMode{RFGreedy,RFSide};

    static bool SaveCandidates(std::string Path,
                               const std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
                               const std::vector<std::vector<Geo::Point3<ScalarType> > > &PolyLine3D,
                               const std::vector<ScalarType> &CandidateSegPriority,
                               const ScalarType StepSize)
    {
        std::ofstream fout(Path.c_str());
        if(!fout) return false;

        assert(CandidateSegUV.size()==PolyLine3D.size());
        assert(CandidateSegUV.size()==CandidateSegPriority.size());
        fout<<"#s "<<CandidateSegUV.size()<<"\n";
        for (size_t i=0;i<CandidateSegUV.size();i++)
        {
            Geo::Point2<ScalarType> P0=CandidateSegUV[i].P(0);
            Geo::Point2<ScalarType> P1=CandidateSegUV[i].P(1);
            fout<<"s "<<i<<"\n";
            fout<<P0.X<<" "<<P0.Y<<" "<<P1.X<<" "<<P1.Y<<"\n";
            fout<<"prio "<<CandidateSegPriority[i]<<"\n";
            fout<<"#p "<<PolyLine3D[i].size()<<"\n";
            for (size_t j=0;j<PolyLine3D[i].size();j++)
                fout<<PolyLine3D[i][j].X<<" "<<PolyLine3D[i][j].Y<<" "<<PolyLine3D[i][j].Z<<"\n";

            //then add conflicts
            std::vector<int> Collisions;
            Geo::Segment2<ScalarType> TestSeg0=CandidateSegUV[i];
            for (size_t j=0;j<CandidateSegUV.size();j++)
            {
                //not check iwth itself
                if (i==j)continue;
                Geo::Segment2<ScalarType> TestSeg1=CandidateSegUV[j];
                bool collide=Collide(TestSeg0,TestSeg1,StepSize);
                if (collide)Collisions.push_back(j);
            }
            fout<<"#c "<<Collisions.size()<<"\n";
            for (size_t j=0;j<Collisions.size();j++)
                fout<<Collisions[j]<<" ";
            fout<<"\n";
        }


        fout.close();
        return true;
    }

    struct BendingConstr
    {
        std::pair<int,int> E[3];
        ScalarType Lambda[3];
        ScalarType alpha;

        BendingConstr()
        {
            E[0]=std::pair<int,int>(-1,-1);
            E[1]=std::pair<int,int>(-1,-1);
            E[2]=std::pair<int,int>(-1,-1);
            Lambda[0]=-1;
            Lambda[1]=-1;
            Lambda[2]=-1;
            alpha=-1;
        }

        Geo::Point3<ScalarType> P(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                  int IndexE,int IndexS)
        {
            assert(IndexE>=0);
            assert(IndexE<3);
            assert(IndexS>=0);
            assert(IndexS<2);
            int IndexV=-1;
            if (IndexS==0)
                IndexV=E[IndexE].first;
            else
                IndexV=E[IndexE].second;
            assert(IndexV>=0);
            assert(IndexV<VertPos3D.size());
            return (VertPos3D[IndexV]);
        }

        Geo::Point2<ScalarType> P(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                  int IndexE,int IndexS)
        {
            assert(IndexE>=0);
            assert(IndexE<3);
            assert(IndexS>=0);
            assert(IndexS<2);
            int IndexV=-1;
            if (IndexS==0)
                IndexV=E[IndexE].first;
            else
                IndexV=E[IndexE].second;
            assert(IndexV>=0);
            assert(IndexV<VertPosUV.size());
            return (VertPosUV[IndexV]);
        }

        Geo::Point2<ScalarType> InterpP(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,int IndexE)
        {
            Geo::Point2<ScalarType> P0=P(VertPosUV,IndexE,0);
            Geo::Point2<ScalarType> P1=P(VertPosUV,IndexE,1);
            return (P0*Lambda[IndexE]+P1*(1-Lambda[IndexE]));
        }

        void UpdateAlpha(const std::vector<Geo::Point2<ScalarType> > &VertPosUV)
        {
            Geo::Point2<ScalarType> P0=InterpP(VertPosUV,0);
            Geo::Point2<ScalarType> P1=InterpP(VertPosUV,1);
            Geo::Point2<ScalarType> P2=InterpP(VertPosUV,2);
            alpha=1-(P0-P1).Norm()/(P2-P0).Norm();
        }

        Geo::Point3<ScalarType> InterpP(const std::vector<Geo::Point3<ScalarType> > &VertPosUV,int IndexE)
        {
            Geo::Point3<ScalarType> P0=P(VertPosUV,IndexE,0);
            Geo::Point3<ScalarType> P1=P(VertPosUV,IndexE,1);
            return (P0*Lambda[IndexE]+P1*(1-Lambda[IndexE]));
        }

        void Print()
        {
            std::cout<<"E0:"<<E[0].first<<","<<E[0].second<<std::endl;
            std::cout<<"E1:"<<E[1].first<<","<<E[1].second<<std::endl;
            std::cout<<"E2:"<<E[2].first<<","<<E[2].second<<std::endl;
        }
    };

    static void FindBendingConstraints(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                       const std::vector<std::vector<int> > &Faces,
                                       const std::vector<Geo::Segment2<ScalarType> > &SelectedSeg,
                                       const std::vector<std::pair<int,int> > &NewEdges,
                                       //const ScalarType StepSize,
                                       std::vector<BendingConstr> &BendingPenalty)
    {
        BendingPenalty.clear();

        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        std::vector<Geo::Segment2<ScalarType> > ToTestSeg;

        //initialize the grid with borders and nex segs
        std::vector<std::pair<int,int> > BorderE;
        Geo::getBorderEdges(Faces,BorderE);

        //        for (size_t i=0;i<BorderE.size();i++)
        //        {
        //            BendingConstr BConstr;
        //            BConstr.E[0].first=BorderE[i].first;
        //            BConstr.E[0].second=BorderE[i].second;
        //            BConstr.E[1].first=BorderE[i].first;
        //            BConstr.E[1].second=BorderE[i].second;
        //            BConstr.E[2].first=BorderE[i].first;
        //            BConstr.E[2].second=BorderE[i].second;
        //            BendingPenalty.push_back(BConstr);
        //        }
        //        return;

        for (size_t i=0;i<BorderE.size();i++)
        {
            int IndexV0=BorderE[i].first;
            int IndexV1=BorderE[i].second;
            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<VertPosUV.size());
            assert(IndexV1<VertPosUV.size());

            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
            ToTestSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
        }
        for (size_t i=0;i<NewEdges.size();i++)
        {
            int IndexV0=NewEdges[i].first;
            int IndexV1=NewEdges[i].second;
            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<VertPosUV.size());
            assert(IndexV1<VertPosUV.size());

            Geo::Point2<ScalarType> P0=VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1=VertPosUV[IndexV1];
            ToTestSeg.push_back(Geo::Segment2<ScalarType>(P0,P1));
        }

        std::vector<std::pair<int,int> > ExtremeV=BorderE;
        ExtremeV.insert(ExtremeV.end(),NewEdges.begin(),NewEdges.end());
        SegIndex2D.Init(ToTestSeg);

        std::vector<Geo::Point2<ScalarType> > Ori;
        std::vector<Geo::Point2<ScalarType> > Dir0;
        std::vector<Geo::Point2<ScalarType> > Dir2;

        //then start sampling the segment
        int numInterval=4;
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        for (size_t i=0;i<SelectedSeg.size();i++)
        {
            Geo::Segment2<ScalarType> curr_s=SelectedSeg[i];
            //            int numInterval=floor(0.5+Geo::Lenght(curr_s)/StepSize);
            //            numInterval=std::max(numInterval,minInterval+1);
            ScalarType StepSize=Geo::Lenght(curr_s)/numInterval;

            Geo::Point2<ScalarType> StepDir=curr_s.P(1)-curr_s.P(0);
            StepDir.Normalize();
            Geo::Point2<ScalarType> OrigP=curr_s.P(0)+StepDir*StepSize/2;

            for (int j=0;j<numInterval;j++)
            {
                Geo::Point2<ScalarType> CurrP=OrigP;
                CurrP+=StepDir*StepSize*j;

                //start from half step
                Ori.push_back(CurrP);

                Geo::Point2<ScalarType> OrthoDir=StepDir;
                OrthoDir.Normalize();
                OrthoDir=Geo::Orthogonal(OrthoDir);
                OrthoDir=OrthoDir*UVBox.Diag();
                Dir0.push_back(OrthoDir);
                Dir2.push_back(-OrthoDir);
            }
        }

        assert(Ori.size()==Dir0.size());
        assert(Ori.size()==Dir2.size());
        assert(Ori.size()>=numInterval);

        for (size_t i=0;i<Ori.size();i++)
        {

            //find the three points
            BendingConstr BConstr;

            //set the central V
            int closIDX;
            ScalarType lambda1;
            SegIndex2D.ClosestSeg(ToTestSeg,Ori[i],closIDX,BConstr.Lambda[1]);
            assert(closIDX>=0);
            assert(closIDX<ExtremeV.size());
            BConstr.E[1]=ExtremeV[closIDX];

            //move a bit to not intersect the same
            Geo::Point2<ScalarType> Orig_mv0=Ori[i]+Dir0[i]*0.000001;
            Geo::Point2<ScalarType> Orig_mv1=Ori[i]+Dir2[i]*0.000001;

            int IntIdx0=-1;
            bool found0=SegIndex2D.FirstInteresect(ToTestSeg,Orig_mv0,Dir0[i],IntIdx0,BConstr.Lambda[0]);
            if (!found0)continue;
            assert(IntIdx0>=0);
            assert(IntIdx0<ExtremeV.size());
            BConstr.E[0]=ExtremeV[IntIdx0];

            int IntIdx2=-1;
            bool found2=SegIndex2D.FirstInteresect(ToTestSeg,Orig_mv1,Dir2[i],IntIdx2,BConstr.Lambda[2]);
            if (!found2)continue;
            assert(IntIdx2>=0);
            assert(IntIdx2<ExtremeV.size());
            BConstr.E[2]=ExtremeV[IntIdx2];
            BConstr.UpdateAlpha(VertPosUV);
            BendingPenalty.push_back(BConstr);
        }
    }

    static void RefinePatch(std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                            std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                            std::vector<std::vector<int> > &Faces,
                            const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                            const std::vector<int> &CornersIDX,
                            const ScalarType StepSize,
                            std::vector<std::pair<int,int> > &NewEdges,
                            std::vector<BendingConstr> &BendingConstr,
                            bool printDBG=false)/*,
                            RefineMode RFMode=RFSide,
                            std::string SavePath=std::string())*/
    {

        //std::cout<<"After Filtering "<<FilteredSeg.size()<<" candidates"<<std::endl;
        std::vector<Geo::Segment2<ScalarType> > SelectedSeg;

        SampleSegByInterpolate(VertPos3D,VertPosUV,Faces,CrossUV,CornersIDX,StepSize,SelectedSeg,printDBG);

        //        if (RFMode==RFGreedy)
        //            SampleRulingGreedy(VertPos3D,VertPosUV,Connectivity,CrossUV,
        //                               StepSize,SelectedSeg,SavePath);
        //        if (RFMode==RFSide)
        //            SampleRulingSides(VertPos3D,VertPosUV,Connectivity,CrossUV,
        //                              CornersIDX,StepSize,SelectedSeg);

        std::vector<std::vector<Geo::Point2<ScalarType> > >  PolyL;
        for (size_t i=0;i<SelectedSeg.size();i++)
        {
            Geo::Segment2<ScalarType> CurrS=SelectedSeg[i];
            Geo::Scale(CurrS,1.001);
            PolyL.resize(PolyL.size()+1);
            PolyL.back().push_back(CurrS.P(0));
            PolyL.back().push_back(CurrS.P(1));
        }

        RefineMesh<ScalarType>::SplitMeshWithUVPolylines(VertPos3D,VertPosUV,
                                                         Faces,PolyL,
                                                         NewEdges,0,false);
        //then retrieve the edges

        FindBendingConstraints(VertPosUV,Faces,SelectedSeg,NewEdges,BendingConstr);
    }

    static void MakeConsistentAlongEdges(std::vector<Geo::Point3<ScalarType> > &VertPos,
                                         std::vector<std::vector<int> > &Faces)
    {

        //WriteOBJ("test0.obj",VertPos,Faces);

        bool inserted=false;
        do{
            std::vector<Geo::Point3<ScalarType> > VertPosMerged=VertPos;
            std::vector<std::vector<int> > FacesMerged=Faces;
            RemoveDuplicatedVert<ScalarType>(VertPosMerged,FacesMerged);

            inserted=false;
            std::vector<size_t> bordervIDX;
            Geo::getBorderVert(FacesMerged,bordervIDX);

            std::vector<std::pair<int,int> > BorderE;
            Geo::getBorderEdges(FacesMerged,BorderE);
            std::vector<Geo::Segment3<ScalarType> > BorderESeg;
            for (size_t i=0;i<BorderE.size();i++)
            {
                int IndexV0=BorderE[i].first;
                int IndexV1=BorderE[i].second;
                Geo::Point3<ScalarType> P0=VertPosMerged[IndexV0];
                Geo::Point3<ScalarType> P1=VertPosMerged[IndexV1];
                BorderESeg.push_back(Geo::Segment3<ScalarType>(P0,P1));
            }

            ScalarType DistThr=AvgEdgeLen(VertPos,Faces)*0.001;

            std::map<Geo::Segment3<ScalarType> ,Geo::Point3<ScalarType> > SplitSeg;

            //then find place to split
            for (size_t i=0;i<bordervIDX.size();i++)
            {
                assert(bordervIDX[i]>=0);
                assert(bordervIDX[i]<VertPosMerged.size());
                Geo::Point3<ScalarType> CurrP=VertPosMerged[bordervIDX[i]];
                for (size_t j=0;j<BorderESeg.size();j++)
                {
                    Geo::Segment3<ScalarType> curr_s=BorderESeg[j];
                    curr_s.Sort();
                    if (curr_s.P(0)==CurrP)continue;
                    if (curr_s.P(1)==CurrP)continue;
                    ScalarType currD=Geo::Distance(curr_s,CurrP);
                    if (currD>DistThr)continue;
                    SplitSeg[curr_s]=CurrP;
                }
            }

            //then do the split
            std::vector<std::vector<int> > NextF,NextE;
            Geo::getFFAdjacency(FacesMerged,NextF,NextE);
            std::vector<Geo::Point2<ScalarType> > PosUV(VertPos.size(),
                                                        Geo::Point2<ScalarType>(0,0));
            int size0=Faces.size();
            std::set<std::pair<Geo::Point3<ScalarType>,Geo::Point3<ScalarType> > > MarkedE;

            for (size_t i=0;i<size0;i++)
            {
                bool do_split=false;

                bool to_split[3]={false,false,false};
                Geo::Point3<ScalarType> Interp3D[3];
                Geo::Point2<ScalarType> InterpUV[3];

                for (size_t j=0;j<3;j++)
                {
                    //to_split[j]=false;
                    if (NextF[i][j]!=-1)continue;

                    int IndexV0=Faces[i][j];
                    int IndexV1=Faces[i][(j+1)%3];
                    Geo::Point3<ScalarType> P0=VertPos[IndexV0];
                    Geo::Point3<ScalarType> P1=VertPos[IndexV1];
                    Geo::Segment3<ScalarType> test_seg(P0,P1);
                    test_seg.Sort();

                    //to_split[j]=false;
                    InterpUV[j]=Geo::Point2<ScalarType>(0,0);
                    if (SplitSeg.count(test_seg)==0)continue;
                    to_split[j]=true;

                    Interp3D[j]=SplitSeg[test_seg];
                    do_split=true;
                }
                if (!do_split)continue;
                inserted=true;
                //std::cout<<"Splitting"<<std::endl;
                RefineMesh<ScalarType>::SplitTriangleFace(VertPos,PosUV,Faces,
                                                          i,to_split,Interp3D,
                                                          InterpUV,MarkedE);



            }
            //RemoveDuplicatedVert<ScalarType>(VertPosMerged,FacesMerged);
        }while (inserted);
        //WriteOBJ("test1.obj",VertPos,Faces);
        //merge
    }
};
#endif
