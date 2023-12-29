#ifndef DEVELOPABLE_PATCH
#define DEVELOPABLE_PATCH

#include <point3.h>
#include <point2.h>
#include "cross_field.h"
#include "eigen_interface.h"
#include <box2.h>
#include <Space_Query/triangle_grid_2D.h>
#include <Space_Query/segment_grid_2D.h>
#include <mesh_refine.h>
#include <mesh_functions.h>
#include <mesh_sampling.h>

template <class ScalarType>
class DevelopablePatch
{

    //    static Geo::Point2<ScalarType> Get2DFlatDir(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                                const int FacesIdx)
    //    {
    //        assert(FacesIdx>=0);
    //        assert(FacesIdx<FaceCurvUV.size());
    //        Geo::Point3<ScalarType> DirFlat3D=FaceCurvUV[FacesIdx].GetSmallestKDir();
    //        Geo::Point2<ScalarType> DirFlat(DirFlat3D.X,DirFlat3D.Y);
    //        DirFlat.Normalize();
    //        return DirFlat;
    //    }

    //    static void  Get2DBendDir(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                              const int FacesIdx,
    //                              Geo::Point2<ScalarType> &DirBend,
    //                              ScalarType &BendVal)
    //    {
    //        assert(FacesIdx>=0);
    //        assert(FacesIdx<FaceCurvUV.size());
    //        Geo::Point3<ScalarType> DirBend3D=FaceCurvUV[FacesIdx].GetBiggestKDir();
    //        DirBend= Geo::Point2<ScalarType>(DirBend3D.X,DirBend3D.Y);
    //        DirBend.Normalize();
    //        BendVal=std::max(fabs(FaceCurvUV[FacesIdx].K[0]),fabs(FaceCurvUV[FacesIdx].K[1]));
    //    }

    //    static ScalarType GetPriority(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                  const Geo::Point2<ScalarType> &DirSample,
    //                                  const int FacesIdx)
    //    {
    //        Geo::Point2<ScalarType> DirBend;
    //        ScalarType BendVal=0;
    //        Get2DBendDir(FaceCurvUV,FacesIdx,DirBend,BendVal);
    //        ScalarType MisAlignVal=1-fabs(Geo::Dot(DirBend,DirSample));
    //        MisAlignVal*=BendVal;
    //        return(MisAlignVal);
    //    }

    //    static bool SampleDirection(const Geo::Point2<ScalarType> &StartingPos,
    //                                const Geo::Point2<ScalarType> &MovDir,
    //                                const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                const std::vector<std::vector<int> > &Faces,
    //                                const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
    //                                const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
    //                                const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                                const ScalarType SampleStep,
    //                                Geo::Point2<ScalarType> &EndPos,
    //                                ScalarType &CandidateSegPriority)
    //    {
    //        std::vector<Geo::Point3<ScalarType> >  SampledPos3D;
    //        std::vector<Geo::Point2<ScalarType> >  SampledPos2D;

    //        Geo::Point2<ScalarType> CurrPos=StartingPos;
    //        CandidateSegPriority=0;
    //        int NumAvg=0;

    //        //sample one side
    //        bool IsInside=true;
    //        Geo::Point2<ScalarType> OldPos=CurrPos;

    //        do{
    //            int FacesIn;
    //            Geo::Point3<ScalarType> BaryCoords;
    //            IsInside=Index2D.FirstTrianglesOverPoint(VertPosUV,Faces,CurrPos,FacesIn,BaryCoords);
    //            SampledPos2D.push_back(CurrPos);

    //            Geo::Point3<ScalarType> Pos3D=InterpolatePosTriMesh(VertPos3D,Faces,FacesIn,BaryCoords);
    //            SampledPos3D.push_back(Pos3D);

    //            if (IsInside)
    //            {
    //                OldPos=CurrPos;
    //                CurrPos+=MovDir*(SampleStep);
    //                //CandidateSegPriority+=GetPriority(FaceCurvUV,MovDir,FacesIn);
    //                NumAvg++;
    //            }
    //        }while (IsInside);

    ////        CandidateSegPriority/=NumAvg;
    ////        assert(OldPos!=CurrPos);
    //        Geo::Segment2<ScalarType> test_seg(CurrPos,OldPos);
    //        std::vector<int> IntSegIdx;
    //        std::vector<Geo::Point2<ScalarType> > IntSegPos;
    //        SegIndex2D.InteresectSeg(BorderSeg,test_seg,IntSegIdx,IntSegPos);


    //        if (IntSegPos.size()>0)
    //        {
    //            EndPos=IntSegPos[0];
    //            ScalarType Lenght3D=0;
    //            ScalarType Lenght2D=0;
    //            for (size_t i=0;i<SampledPos3D.size()-1;i++)
    //            {
    //                Lenght3D+=(SampledPos3D[i]-SampledPos3D[i+1]).Norm();
    //                Lenght2D+=(SampledPos2D[i]-SampledPos2D[i+1]).Norm();
    //            }
    //            std::cout<<"L 3D: "<<Lenght3D<<std::endl;
    //            std::cout<<"L 2D: "<<Lenght2D<<std::endl<<std::endl<<std::endl;
    //            CandidateSegPriority=1/(0.00001+((Lenght3D-Lenght2D)/Lenght2D));
    //            return true;
    //        }

    //        return false;
    //    }

    //    static bool SampleSegment(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                              const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                              const std::vector<std::vector<int> > &Faces,
    //                              const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
    //                              const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
    //                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                              const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                              const Geo::Point2<ScalarType> &StartingPos,
    //                              const Geo::Point2<ScalarType> &StartingDir,
    //                              const ScalarType SampleStep,
    //                              Geo::Segment2<ScalarType>  &CandidateSegUV,
    //                              ScalarType &CandidateSegPriority)
    //    {
    //        Geo::Point2<ScalarType> CurrPos=StartingPos;
    //        Geo::Point2<ScalarType> MovDir=StartingDir;
    //        MovDir.Normalize();

    //        Geo::Point2<ScalarType> EndPos0;
    //        ScalarType CandidateSegPriority0;

    //        bool sampled0=SampleDirection(StartingPos,MovDir,VertPos3D,
    //                                      VertPosUV,Faces,
    //                                      FaceCurvUV,Index2D,BorderSeg,SegIndex2D,
    //                                      SampleStep,EndPos0,CandidateSegPriority0);
    //        EndPos0+=MovDir*SampleStep;
    //        if (!sampled0){std::cout<<"dede "<<std::endl;return false;}

    //        Geo::Point2<ScalarType> EndPos1;
    //        ScalarType CandidateSegPriority1;
    //        MovDir=-MovDir;
    //        bool sampled1=SampleDirection(StartingPos,MovDir,VertPos3D,
    //                                      VertPosUV,Faces,
    //                                      FaceCurvUV,Index2D,BorderSeg,SegIndex2D,
    //                                      SampleStep,EndPos1,CandidateSegPriority1);
    //        EndPos1+=MovDir*SampleStep;
    //        if (!sampled1){std::cout<<"dede "<<std::endl;return false;}

    //        CandidateSegUV=Geo::Segment2<ScalarType>(EndPos0,EndPos1);

    //        ScalarType L0=(CurrPos-EndPos0).Norm();
    //        ScalarType L1=(CurrPos-EndPos1).Norm();
    //        ScalarType W0=(L0)/(L1+L0);
    //        ScalarType W1=(1-W0);
    //        CandidateSegPriority=(CandidateSegPriority0*W0+CandidateSegPriority1*W1);
    //        return true;
    //    }


    static bool EsteemLenght(const Geo::Segment2<ScalarType> &TestSeg,
                             const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                             const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                             const std::vector<std::vector<int> > &Faces,
                             const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                             ScalarType &LenghtCurv,ScalarType &LenghtStraight,
                             std::vector<Geo::Point3<ScalarType> > &SampledPos3D,
                             int NumSample=10)
    {
        SampledPos3D.clear();
        //std::vector<Geo::Point2<ScalarType> >  SampledPos2D;

        Geo::Point3<ScalarType> SampledPos;
        ScalarType StepSize= Lenght(TestSeg)/NumSample;

        Geo::Point2<ScalarType> SampleOrig=TestSeg.P(0);
        Geo::Point2<ScalarType> SampleDir=(TestSeg.P(1)-TestSeg.P(0));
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

    static bool SampleSegment(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                              const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                              const std::vector<std::vector<int> > &Faces,
                              const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                              const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                              const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                              const Geo::Point2<ScalarType> &StartingPos,
                              const Geo::Point2<ScalarType> &StartingDir,
                              Geo::Segment2<ScalarType>  &CandidateSegUV,
                              ScalarType &CandidateSegPriority,
                              std::vector<Geo::Point3<ScalarType> > &SampledPos3D)
    {
        SampledPos3D.clear();

        Geo::Point2<ScalarType> TestP0=StartingPos;
        Geo::Point2<ScalarType> MovDir=StartingDir;
        MovDir.Normalize();
        ScalarType MovL=SegIndex2D.bbox.Diag();
        MovDir=MovDir*MovL;

        Geo::Point2<ScalarType> EndPos0;
        int IntSegIdx0;
        bool HasInt0=SegIndex2D.FirstInteresect(BorderSeg,TestP0,MovDir,IntSegIdx0,EndPos0);
        assert(HasInt0);

        Geo::Point2<ScalarType> EndPos1;
        int IntSegIdx1;
        bool HasInt1=SegIndex2D.FirstInteresect(BorderSeg,TestP0,-MovDir,IntSegIdx1,EndPos1);
        assert(HasInt1);

        assert(EndPos0!=EndPos1);

        CandidateSegUV=Geo::Segment2<ScalarType>(EndPos0,EndPos1);

        //scala a bit to be sure to split the triangles
        Geo::Scale<ScalarType>(CandidateSegUV,(ScalarType)1.01);

        ScalarType LenghtCurv,LenghtStraight;
        bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
                                  Index2D,LenghtCurv,LenghtStraight,
                                  SampledPos3D);
        assert(sampled);
        assert(LenghtCurv>=LenghtStraight);
        CandidateSegPriority=-(LenghtCurv-LenghtStraight)/LenghtStraight;

        return true;
    }

    //    static void FindRulingCandidates(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                     const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                     const std::vector<std::vector<int> > &Faces,
    //                                     const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                     ScalarType SampleStep,
    //                                     std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
    //                                     std::vector<ScalarType> &CandidateSegPriority)
    //    {
    //        //compute the bounding box
    //        Geo::Box2<ScalarType> MeshBB;
    //        MeshBB.Init(VertPosUV);

    //        //then inflate of one sample step
    //        MeshBB.Inflate(SampleStep/2);

    //        //then sample
    //        int DimX=floor(0.5+MeshBB.DimX()/SampleStep);
    //        int DimY=floor(0.5+MeshBB.DimX()/SampleStep);
    //        DimX=std::max(DimX,1);
    //        DimY=std::max(DimY,1);

    //        //then initialize the grid
    //        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
    //        TriIndex2D.Init(VertPosUV,Faces);

    //        //initialize the grid with borders
    //        std::vector<std::pair<int,int> > BorderE;
    //        Geo::getBorderEdges(Faces,BorderE);
    //        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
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
    //        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
    //        SegIndex2D.Init(BorderSeg);


    //        CandidateSegUV.clear();
    //        CandidateSegPriority.clear();

    //        //save the one that have been sampled or not
    //        std::vector<std::vector<int> > Sampled(DimX,std::vector<int>(DimY,-1));
    //        for (int Xi=0;Xi<DimX;Xi++)
    //            for (int Yi=0;Yi<DimY;Yi++)
    //            {
    //                Geo::Point2<ScalarType> CurrP=MeshBB.Min;
    //                CurrP.X+=SampleStep*Xi;
    //                CurrP.Y+=SampleStep*Yi;
    //                int FacesIn;
    //                Geo::Point3<ScalarType> BaryCoords;
    //                bool found=TriIndex2D.FirstTrianglesOverPoint(VertPosUV,Faces,CurrP,FacesIn,BaryCoords);

    //                if (found)
    //                {

    //                    assert(FacesIn>=0);
    //                    assert(FacesIn<FaceCurvUV.size());

    //                    //Geo::Point2<ScalarType> DirFlat=Get2DFlatDir(FaceCurvUV,FacesIn);
    //                    for (int d=0;d<2;d++)
    //                    {
    //                        Geo::Point3<ScalarType> DirSample3D=FaceCurvUV[FacesIn].D[d];
    //                        Geo::Point2<ScalarType> DirSample(DirSample3D.X,DirSample3D.Y);
    //                        //then sample the segment
    //                        Geo::Segment2<ScalarType>  SampledSeg(CurrP,CurrP);
    //                        ScalarType SampledPriority;


    ////                        bool has_sampled=SampleSegment(VertPos3D,
    ////                                                       VertPosUV,Faces,TriIndex2D,
    ////                                                       BorderSeg,SegIndex2D,FaceCurvUV,
    ////                                                       CurrP,DirSample,SampleStep,SampledSeg,
    ////                                                       SampledPriority);
    //                        bool has_sampled=SampleSegment(VertPos3D,
    //                                                       VertPosUV,Faces,TriIndex2D,
    //                                                       BorderSeg,SegIndex2D,FaceCurvUV,
    //                                                       CurrP,DirSample,SampledSeg,
    //                                                       SampledPriority);
    //                        if (!has_sampled)continue;
    //                        //should have been extended
    //                        assert(SampledSeg.P(0)!=CurrP);
    //                        assert(SampledSeg.P(1)!=CurrP);

    //                        CandidateSegUV.push_back(SampledSeg);
    //                        CandidateSegPriority.push_back(SampledPriority);
    //                        Sampled[Xi][Yi]=CandidateSegUV.size()-1;
    //                    }
    //                }
    //            }

    //    }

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

    static void FindRulingCandidates(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                     const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                     const std::vector<std::vector<int> > &Faces,
                                     const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                                     ScalarType SampleStep,
                                     std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
                                     std::vector<std::vector<Geo::Point3<ScalarType> > > &PolyLines3D,
                                     std::vector<ScalarType> &CandidateSegPriority)
    {
        int MinSample=20;
        ScalarType AdgEdgeL=AvgEdgeLen<ScalarType>(VertPos3D,Faces);
        int StepSample=floor(0.5+(SampleStep/(0.86602540378* AdgEdgeL)));
        StepSample=std::max(StepSample,1);
        //std::cout<<"Sample:"<<StepSample<<std::endl;
        //sample faces
        std::vector<int> SelectedF;
        Geo::MeshSampling<ScalarType>::SampleFaces(Faces,StepSample,SelectedF);
        if (SelectedF.size()<MinSample)
        {
            for (size_t i=0;i<Faces.size();i++)
                SelectedF.push_back(i);
        }
        //then initialize the grid
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        CandidateSegUV.clear();
        CandidateSegPriority.clear();
        PolyLines3D.clear();

        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        //sample segments
        for (size_t i=0;i<SelectedF.size();i++)
        {
            int SampledF=SelectedF[i];
            assert(SampledF>=0);
            assert(SampledF<Faces.size());
            int indexV0=Faces[SampledF][0];
            int indexV1=Faces[SampledF][1];
            int indexV2=Faces[SampledF][2];

            assert(indexV0>=0);
            assert(indexV0<VertPosUV.size());
            Geo::Point2<ScalarType> P0=VertPosUV[indexV0];

            assert(indexV1>=0);
            assert(indexV1<VertPosUV.size());
            Geo::Point2<ScalarType> P1=VertPosUV[indexV1];

            assert(indexV2>=0);
            assert(indexV2<VertPosUV.size());
            Geo::Point2<ScalarType> P2=VertPosUV[indexV2];

            Geo::Point2<ScalarType> baryF=(P0+P1+P2)/3;
            Geo::Point3<ScalarType> DirSample3D0=FaceCurvUV[SampledF].D[0];
            Geo::Point3<ScalarType> DirSample3D1=FaceCurvUV[SampledF].D[1];

            Geo::Point2<ScalarType> DirSampleUV_0(DirSample3D0.X,DirSample3D0.Y);
            Geo::Point2<ScalarType> DirSampleUV_1(DirSample3D1.X,DirSample3D1.Y);

            Geo::Segment2<ScalarType> Seg0,Seg1;
            ScalarType Prio0,Prio1;

            std::vector<Geo::Point3<ScalarType> > CurrPoly0;
            bool has_sampled0=SampleSegment(VertPos3D, VertPosUV,Faces,TriIndex2D,
                                            BorderSeg,SegIndex2D,FaceCurvUV,baryF,
                                            DirSampleUV_0,Seg0,Prio0,CurrPoly0);
            if (has_sampled0)
            {
                CandidateSegUV.push_back(Seg0);
                CandidateSegPriority.push_back(Prio0);
                PolyLines3D.push_back(CurrPoly0);
            }

            std::vector<Geo::Point3<ScalarType> > CurrPoly1;
            bool has_sampled1=SampleSegment(VertPos3D, VertPosUV,Faces,TriIndex2D,
                                            BorderSeg,SegIndex2D,FaceCurvUV,baryF,
                                            DirSampleUV_1,Seg1,Prio1,CurrPoly1);
            if (has_sampled1)
            {
                CandidateSegUV.push_back(Seg1);
                CandidateSegPriority.push_back(Prio1);
                PolyLines3D.push_back(CurrPoly1);
            }
        }
    }

    static bool Collide(const Geo::Segment2<ScalarType> &Seg0,
                        const Geo::Segment2<ScalarType> &Seg1,
                        const ScalarType &MinDist)
    {
        //        ScalarType lambda=0;
        //        if (Geo::Intersect<ScalarType>(Seg0,Seg1,lambda))return true;

        //        //then compute area between the segs
        //        Geo::Point2<ScalarType> P0_s0=Seg0.P(0);
        //        Geo::Point2<ScalarType> P1_s0=Seg0.P(1);

        //        Geo::Point2<ScalarType> P0_s1=Seg1.P(0);
        //        Geo::Point2<ScalarType> P1_s1=Seg1.P(1);

        //        ScalarType D0=std::min((P0_s0-P0_s1).Norm(),(P0_s0-P1_s1).Norm());
        //        ScalarType D1=std::min((P1_s0-P0_s1).Norm(),(P1_s0-P1_s1).Norm());
        //        if ((D0*0.5+D1*0.5)<Dist)return true;

        Geo::Point2<ScalarType> p0,p1;
        ScalarType Dist=ClosestPoint(Seg0,Seg1,p0,p1);
        return(Dist<MinDist);
    }

    static void AddCandidatesByPriority(const std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
                                        const std::vector<ScalarType> &CandidateSegPriority,
                                        std::vector<Geo::Segment2<ScalarType> > &FilteredSeg,
                                        ScalarType SampleStep)
    {

        FilteredSeg.clear();

        assert(CandidateSegPriority.size()==CandidateSegUV.size());


        std::vector<std::pair<ScalarType,int> > SortedCand;
        for (size_t i=0;i<CandidateSegUV.size();i++)
            SortedCand.push_back(std::pair<ScalarType,int>(CandidateSegPriority[i],i));

        std::sort(SortedCand.begin(),SortedCand.end());
        std::reverse(SortedCand.begin(),SortedCand.end());
        for (size_t i=0;i<SortedCand.size();i++)
        {
            int IndexSeg=SortedCand[i].second;
            assert(IndexSeg>=0);
            assert(IndexSeg<CandidateSegUV.size());
            Geo::Segment2<ScalarType> CurrSeg=CandidateSegUV[IndexSeg];

            //bool intersect_prev=false;
            bool close_prev=false;
            //check if intersect some of previously inserted
            for (size_t j=0;j<FilteredSeg.size();j++)
            {
                Geo::Segment2<ScalarType> TestSeg=FilteredSeg[j];

                close_prev|=Collide(CurrSeg,TestSeg,SampleStep);
                if (close_prev)break;
            }
            if (!close_prev)
                FilteredSeg.push_back(CurrSeg);
        }
    }

    static void SampleRulingGreedy(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                   const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                   const std::vector<std::vector<int> > &Connectivity,
                                   const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                                   const ScalarType StepSize,
                                   std::vector<Geo::Segment2<ScalarType> > &SelectedSeg,
                                   std::string SavePath=std::string())
    {
        //compute the bounding box
        Geo::Box2<ScalarType> MeshBB;
        MeshBB.Init(VertPosUV);
        //find candidates
        std::vector<Geo::Segment2<ScalarType> > CandidateSegUV;
        std::vector<ScalarType> CandidateSegPriority;
        //std::vector<Geo::Segment2<ScalarType> > SampledSeg;
        std::vector<std::vector<Geo::Point3<ScalarType> > > PolyLines3D;

        FindRulingCandidates(VertPos3D,VertPosUV,Connectivity,CrossUV,StepSize,
                             CandidateSegUV,PolyLines3D,CandidateSegPriority);

        if (!SavePath.empty())
        {
            SaveCandidates(SavePath,CandidateSegUV,PolyLines3D,CandidateSegPriority,StepSize);
        }

        assert(CandidateSegUV.size()==CandidateSegPriority.size());
        assert(CandidateSegUV.size()>=3);

        //std::cout<<"Sampled "<<CandidateSegUV.size()<<" candidates"<<std::endl;

        //add one by one by priority
        //std::vector<Geo::Segment2<ScalarType> > FilteredSeg;
        AddCandidatesByPriority(CandidateSegUV,CandidateSegPriority,SelectedSeg,StepSize);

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
        Geo::Point2<ScalarType> Dir=P0-P1;
        ScalarType L=Dir.Norm();
        Dir.Normalize();

        int C=CornersIDX[IndexCorn];
        Geo::Point2<ScalarType> P=VertPosUV[C];
        P0=P+Dir*L;
        P1=P-Dir*L;
        Geo::Segment2<ScalarType> SideSeg(P0,P1);
        return SideSeg;
    }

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

//        std::cout<<"num_steps:"<<num_steps<<std::endl;
//        for (size_t i=0;i<num_steps;i++)
//        {
//           //std::cout<<"currW:"<<CurrW<<std::endl;
//           Geo::Point2<ScalarType> MidPInt=MidP0*(CurrW)+MidP1*(1-CurrW);
//           Geo::Point2<ScalarType> DirInt=Dir0*(CurrW)+Dir1*(1-CurrW);
//           DirInt.Normalize();
//           DirInt=DirInt*MaxL;

//           CurrW+=StepW;

//           int FirstIntSegIdx;
//           Geo::Point2<ScalarType> EndSeg0;
//           bool found=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,DirInt,FirstIntSegIdx,EndSeg0);
//           if (!found)continue;

//           Geo::Point2<ScalarType> EndSeg1;
//           found=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,-DirInt,FirstIntSegIdx,EndSeg1);
//           if (!found)continue;

//           Geo::Segment2<ScalarType> CurrSampledSeg(EndSeg0,EndSeg1);

//           //make slighly bigger to intersect borders
//           Geo::Scale(CurrSampledSeg,1.01);

//           //check if intersect with others
//           bool has_intersect=false;
//           for (size_t i=0;i<SampledSeg.size();i++)
//           {
//               ScalarType lambda;
//               if (Geo::Intersect(SampledSeg[i],CurrSampledSeg,lambda))
//               {
//                   has_intersect=true;
//                   break;
//               }
//           }
//           if (!has_intersect)
//               SampledSeg.push_back(CurrSampledSeg);


//        }
//    }

    static void FindSubSegments(const Geo::Segment2<ScalarType> &seg0,
                                const Geo::Segment2<ScalarType> &seg1,
                                const ScalarType MaxL,
                                const int num_steps,
                                const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                std::vector<Geo::Segment2<ScalarType> > &SampledSeg)
    {
        SampledSeg.clear();
        ScalarType StepW=((ScalarType)1)/((ScalarType)(num_steps));
        ScalarType CurrW=StepW/2;

        assert(seg0.P(0)!=seg0.P(1));
        assert(seg1.P(0)!=seg1.P(1));

        assert(seg0.P(0)!=seg1.P(0));
        assert(seg0.P(0)!=seg1.P(1));

        assert(seg0.P(1)!=seg1.P(0));
        assert(seg0.P(1)!=seg1.P(1));

        Geo::Point2<ScalarType> MidP0=seg0.P(0)*0.5+seg0.P(1)*0.5;
        Geo::Point2<ScalarType> Dir0=seg0.P(0)-seg0.P(1);
        Dir0.Normalize();

        Geo::Point2<ScalarType> MidP1=seg1.P(0)*0.5+seg1.P(1)*0.5;
        Geo::Point2<ScalarType> Dir1=seg1.P(0)-seg1.P(1);
        Dir1.Normalize();
        if (Geo::Dot(Dir0,Dir1)<0)Dir1=-Dir1;

        //std::cout<<"num_steps:"<<num_steps<<std::endl;
        //
        for (int i=0;i<num_steps;i++)
        {
           //std::cout<<"currW:"<<CurrW<<std::endl;
           Geo::Point2<ScalarType> MidPInt=MidP0*(CurrW)+MidP1*(1-CurrW);
           Geo::Point2<ScalarType> D=Dir0*(CurrW)+Dir1*(1-CurrW);
           D.Normalize();
           Geo::Point2<ScalarType> D0=D;
           Geo::Point2<ScalarType> D1=-D;

           Geo::Point2<ScalarType> D0_Scal=D0*MaxL;
           Geo::Point2<ScalarType> D1_Scal=D1*MaxL;

           CurrW+=StepW;

           int FirstIntSegIdx;
           Geo::Point2<ScalarType> EndSeg0;
           bool found0=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,D0_Scal,FirstIntSegIdx,EndSeg0);
           //if (!found)continue;

           Geo::Point2<ScalarType> EndSeg1;
           bool found1=SegIndex2D.FirstInteresect(BorderSeg,MidPInt,D1_Scal,FirstIntSegIdx,EndSeg1);

           if ((found0)&&(!found1))
           {
               Geo::Point2<ScalarType> StartP=EndSeg0+D0_Scal*0.01;
               found1=SegIndex2D.FirstInteresect(BorderSeg,StartP,D0_Scal,FirstIntSegIdx,EndSeg1);
           }

           if ((!found0)&&(found1))
           {
               Geo::Point2<ScalarType> StartP=EndSeg1+D1_Scal*0.01;
               found0=SegIndex2D.FirstInteresect(BorderSeg,StartP,D1_Scal,FirstIntSegIdx,EndSeg0);
           }

           if ((!found0)||(!found1))continue;

           Geo::Segment2<ScalarType> CurrSampledSeg(EndSeg0,EndSeg1);

           //make slighly bigger to intersect borders
           Geo::Scale(CurrSampledSeg,1.01);

           //check if intersect with others
           bool has_intersect=false;
           for (size_t i=0;i<SampledSeg.size();i++)
           {
               ScalarType lambda;
               if (Geo::Intersect(SampledSeg[i],CurrSampledSeg,lambda))
               {
                   has_intersect=true;
                   break;
               }
           }
           if (!has_intersect)
               SampledSeg.push_back(CurrSampledSeg);


        }
    }

    static ScalarType AvgSegDist(const Geo::Segment2<ScalarType> &seg0,
                                 const Geo::Segment2<ScalarType> &seg1)
    {
        ScalarType h0=std::min((seg0.P(0)-seg1.P(0)).Norm(),(seg0.P(0)-seg1.P(1)).Norm());
        ScalarType h1=std::min((seg0.P(1)-seg1.P(0)).Norm(),(seg0.P(1)-seg1.P(1)).Norm());
        ScalarType h2=std::min((seg1.P(0)-seg0.P(0)).Norm(),(seg1.P(0)-seg0.P(1)).Norm());
        ScalarType h3=std::min((seg1.P(1)-seg0.P(0)).Norm(),(seg1.P(1)-seg0.P(1)).Norm());
        return ((h0+h1+h2+h3)/4);
    }

    static void SampleRulingSides(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                  const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                  const std::vector<std::vector<int> > &Faces,
                                  const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                                  const std::vector<int> &CornersIDX,
                                  const ScalarType StepSize,
                                  std::vector<Geo::Segment2<ScalarType> > &SelectedSeg)
    {
        //std::cout<<"There are "<<CornersIDX.size()<<" corners"<<std::endl;

        //initialize search structures
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        InitBorderSearch(VertPosUV,Faces,BorderSeg,SegIndex2D);

        //all possible sets of segments
        std::vector<std::vector<Geo::Segment2<ScalarType> > > SegmentsGroups;
        std::set<std::pair<int,int> > SideToSideSet;
        std::set<std::pair<int,int> > SideToVertSet;

        //even only add side to side
//        if ((CornersIDX.size()%2)==0)
//        {
            for (int i=0;i<CornersIDX.size();i++)
                for (int j=0;j<CornersIDX.size();j++)
                {
                    int Diff0=fabs(i-j);
                    int L=CornersIDX.size();
                    int Diff=std::min(Diff0,L-Diff0);
                    if (Diff<2)continue;
                    std::pair<int,int> Key(std::min(i,j),std::max(i,j));
                    SideToSideSet.insert(Key);
                }
//        }

        std::vector<std::pair<int,int> > SideToSide(SideToSideSet.begin(),SideToSideSet.end());
//        for (size_t i=0;i<SideToSide.size();i++)
//            std::cout<<SideToSide[i].first<<","<<SideToSide[i].second<<std::endl;

        //odd add side to side and side to vert
        if ((CornersIDX.size()%2)==1)
        {
            for (int i=0;i<CornersIDX.size();i++)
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


        Geo::Box2<ScalarType> MeshBB;
        MeshBB.Init(VertPosUV);
        ScalarType SegL=MeshBB.Diag();
        for (size_t i=0;i<SideToSide.size();i++)
        {
            int IndexS0=SideToSide[i].first;
            int IndexS1=SideToSide[i].second;
            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS0);
            Geo::Segment2<ScalarType> S1=GetSegmentSide(VertPosUV,CornersIDX,IndexS1);

            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);
            //minimum 3
            NumSteps=std::max(NumSteps,3);
            SegmentsGroups.resize(SegmentsGroups.size()+1);
            FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
        }

        for (size_t i=0;i<SideToVert.size();i++)
        {
            int IndexS=SideToVert[i].first;
            int IndexV=SideToVert[i].second;
            Geo::Segment2<ScalarType> S0=GetSegmentSide(VertPosUV,CornersIDX,IndexS);
            Geo::Segment2<ScalarType> S1=GetSegmentVert(VertPosUV,CornersIDX,IndexV);

            int NumSteps=floor(0.5+AvgSegDist(S0,S1)/StepSize);

            //minimum 3
            NumSteps=std::max(NumSteps,3);
            SegmentsGroups.resize(SegmentsGroups.size()+1);
            FindSubSegments(S0,S1,SegL,NumSteps,BorderSeg,SegIndex2D,SegmentsGroups.back());
        }

        //std::cout<<"There are "<<SegmentsGroups.size()<<" groups"<<std::endl;

        //then check the priority for each group
        int chosenGroup=-1;
        ScalarType MinDiff=std::numeric_limits<ScalarType>::max();
        for (size_t i=0;i<SegmentsGroups.size();i++)
        {
            ScalarType CurrGroupDiff=0;
            int num=0;
            for (size_t j=0;j<SegmentsGroups[i].size();j++)
            {
                ScalarType LenghtCurv,LenghtStraight;
                Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroups[i][j];
                std::vector<Geo::Point3<ScalarType> > SampledPos3D;
                bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
                                          TriIndex2D,LenghtCurv,LenghtStraight,
                                          SampledPos3D,10);
                //std::cout<<"sampled:"<<SampledPos3D.size()<<std::endl;
                if(!sampled)continue;
                num++;
                assert(LenghtCurv>=LenghtStraight);
                CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
            }

            CurrGroupDiff/=num;
            if (CurrGroupDiff<MinDiff)
            {
                MinDiff=CurrGroupDiff;
                chosenGroup=i;
            }
        }
        assert(chosenGroup>=0);
        assert(chosenGroup<SegmentsGroups.size());
        SelectedSeg=SegmentsGroups[chosenGroup];
    }

public:

    enum RefineMode{RFGreedy,RFSide};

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

    static void RefinePatch(std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                            std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                            std::vector<std::vector<int> > &Connectivity,
                            const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                            const std::vector<int> &CornersIDX,
                            const ScalarType StepSize,
                            std::vector<std::pair<int,int> > &NewEdges,
                            RefineMode RFMode=RFSide,
                            std::string SavePath=std::string())
    {

        //std::cout<<"After Filtering "<<FilteredSeg.size()<<" candidates"<<std::endl;
        std::vector<Geo::Segment2<ScalarType> > SelectedSeg;
        if (RFMode==RFGreedy)
            SampleRulingGreedy(VertPos3D,VertPosUV,Connectivity,CrossUV,
                               StepSize,SelectedSeg,SavePath);
        if (RFMode==RFSide)
            SampleRulingSides(VertPos3D,VertPosUV,Connectivity,CrossUV,
                              CornersIDX,StepSize,SelectedSeg);

        std::vector<std::vector<Geo::Point2<ScalarType> > >  PolyL;
        for (size_t i=0;i<SelectedSeg.size();i++)
        {
            PolyL.resize(PolyL.size()+1);
            PolyL.back().push_back(SelectedSeg[i].P(0));
            PolyL.back().push_back(SelectedSeg[i].P(1));
        }

        RefineMesh<ScalarType>::SplitMeshWithUVPolylines(VertPos3D,VertPosUV,
                                                         Connectivity,PolyL,
                                                         NewEdges,0,false);

    }

};
#endif
