#ifndef DEVELOPABLE_PATCH
#define DEVELOPABLE_PATCH

#include <point3.h>
#include <point2.h>
#include "ruling_lines.h"
#include "cross_field.h"
#include "eigen_interface.h"
#include <box2.h>
#include <Space_Query/triangle_grid_2D.h>
#include <Space_Query/segment_grid_2D.h>
#include <mesh_refine.h>

//#include "quadrangulation.h"

//#include <connectivity.h>
//#include <point3.h>
//#include <arap.h>
//#include <UV_multi_patch_param.h>
//#include "GL_functions/GLDrawMesh.h"
//#include "developable_contraints.h"
//#include <box3.h>
//#include <best_rotation.h>
//#include <cotangent.h>
//#include <solve/least_squares_lin_constraint_solver.h>
//#include <Space_Query/triangle_grid_3D.h>


template <class ScalarType>
class DevelopablePatch
{

    static Geo::Point2<ScalarType> Get2DFlatDir(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                                                const int FacesIdx)
    {
        assert(FacesIdx>=0);
        assert(FacesIdx<FaceCurvUV.size());
        Geo::Point3<ScalarType> DirFlat3D=FaceCurvUV[FacesIdx].GetSmallestKDir();
        Geo::Point2<ScalarType> DirFlat(DirFlat3D.X,DirFlat3D.Y);
        DirFlat.Normalize();
        return DirFlat;
    }

    //    static ScalarType GetPriority( const std::vector<std::vector<int> > &Faces,
    //                                   const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                   const Geo::Point2<ScalarType> &DirSample,
    //                                   const int FacesIdx)
    //    {
    //        Geo::Point2<ScalarType> DirFlat=Get2DFlatDir(Faces,FaceCurvUV,FacesIdx);
    //        return(fabs(Geo::Dot(DirFlat,DirSample)));
    //    }

    static void  Get2DBendDir(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                              const int FacesIdx,
                              Geo::Point2<ScalarType> &DirBend,
                              ScalarType &BendVal)
    {
        assert(FacesIdx>=0);
        assert(FacesIdx<FaceCurvUV.size());
        Geo::Point3<ScalarType> DirBend3D=FaceCurvUV[FacesIdx].GetBiggestKDir();
        DirBend= Geo::Point2<ScalarType>(DirBend3D.X,DirBend3D.Y);
        DirBend.Normalize();
        BendVal=std::max(fabs(FaceCurvUV[FacesIdx].K[0]),fabs(FaceCurvUV[FacesIdx].K[1]));
    }

    static ScalarType GetPriority(const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                                  const Geo::Point2<ScalarType> &DirSample,
                                  const int FacesIdx)
    {
        Geo::Point2<ScalarType> DirBend;
        ScalarType BendVal=0;
        Get2DBendDir(FaceCurvUV,FacesIdx,DirBend,BendVal);
        ScalarType MisAlignVal=1-fabs(Geo::Dot(DirBend,DirSample));
        MisAlignVal*=BendVal;
        return(MisAlignVal);
    }

    static bool SampleDirection(const Geo::Point2<ScalarType> &StartingPos,
                                const Geo::Point2<ScalarType> &MovDir,
                                const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                const std::vector<std::vector<int> > &Faces,
                                const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                                const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                                const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                                const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                const ScalarType SampleStep,
                                Geo::Point2<ScalarType> &EndPos,
                                ScalarType &CandidateSegPriority)
    {
        Geo::Point2<ScalarType> CurrPos=StartingPos;
        CandidateSegPriority=0;
        int NumAvg=0;

        //sample one side
        bool IsInside=true;
        Geo::Point2<ScalarType> OldPos=CurrPos;
        do{
            int FacesIn;
            Geo::Point3<ScalarType> BaryCoords;
            IsInside=Index2D.FirstTrianglesOverPoint(VertPosUV,Faces,CurrPos,FacesIn,BaryCoords);
            if (IsInside)
            {
                OldPos=CurrPos;
                CurrPos+=MovDir*(SampleStep);
                CandidateSegPriority+=GetPriority(FaceCurvUV,MovDir,FacesIn);
                NumAvg++;
            }
        }while (IsInside);
        CandidateSegPriority/=NumAvg;
        assert(OldPos!=CurrPos);
        Geo::Segment2<ScalarType> test_seg(CurrPos,OldPos);
        std::vector<int> IntSegIdx;
        std::vector<Geo::Point2<ScalarType> > IntSegPos;
        SegIndex2D.InteresectSeg(BorderSeg,test_seg,IntSegIdx,IntSegPos);

        if (IntSegPos.size()>0)
        {
            EndPos=IntSegPos[0];
            return true;
        }

        return false;
    }

    static bool SampleSegment(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                              const std::vector<std::vector<int> > &Faces,
                              const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                              const std::vector<Geo::Segment2<ScalarType> > &BorderSeg,
                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                              const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                              const Geo::Point2<ScalarType> &StartingPos,
                              const Geo::Point2<ScalarType> &StartingDir,
                              const ScalarType SampleStep,
                              Geo::Segment2<ScalarType>  &CandidateSegUV,
                              ScalarType &CandidateSegPriority)
    {
        Geo::Point2<ScalarType> CurrPos=StartingPos;
        Geo::Point2<ScalarType> MovDir=StartingDir;
        MovDir.Normalize();

        Geo::Point2<ScalarType> EndPos0;
        ScalarType CandidateSegPriority0;
        bool sampled0=SampleDirection(StartingPos,MovDir,VertPosUV,Faces,
                                      FaceCurvUV,Index2D,BorderSeg,SegIndex2D,
                                      SampleStep,EndPos0,CandidateSegPriority0);
        EndPos0+=MovDir*SampleStep;
        if (!sampled0){std::cout<<"dede "<<std::endl;return false;}

        Geo::Point2<ScalarType> EndPos1;
        ScalarType CandidateSegPriority1;
        MovDir=-MovDir;
        bool sampled1=SampleDirection(StartingPos,MovDir,VertPosUV,Faces,
                                      FaceCurvUV,Index2D,BorderSeg,SegIndex2D,
                                      SampleStep,EndPos1,CandidateSegPriority1);
        EndPos1+=MovDir*SampleStep;
        if (!sampled1){std::cout<<"dede "<<std::endl;return false;}

        CandidateSegUV=Geo::Segment2<ScalarType>(EndPos0,EndPos1);

        ScalarType L0=(CurrPos-EndPos0).Norm();
        ScalarType L1=(CurrPos-EndPos1).Norm();
        ScalarType W0=(L0)/(L1+L0);
        ScalarType W1=(1-W0);
        CandidateSegPriority=(CandidateSegPriority0*W0+CandidateSegPriority1*W1);
        return true;
    }

    static void FindRulingCandidates(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                                     const std::vector<std::vector<int> > &Faces,
                                     const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
                                     ScalarType SampleStep,
                                     std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
                                     std::vector<ScalarType> &CandidateSegPriority)
    {
        //compute the bounding box
        Geo::Box2<ScalarType> MeshBB;
        MeshBB.Init(VertPosUV);

        //then inflate of one sample step
        MeshBB.Inflate(SampleStep/2);

        //then sample
        int DimX=floor(0.5+MeshBB.DimX()/SampleStep);
        int DimY=floor(0.5+MeshBB.DimX()/SampleStep);
        DimX=std::max(DimX,1);
        DimY=std::max(DimY,1);

        //then initialize the grid
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV,Faces);

        //initialize the grid with borders
        std::vector<std::pair<int,int> > BorderE;
        Geo::getBorderEdges(Faces,BorderE);
        std::vector<Geo::Segment2<ScalarType> > BorderSeg;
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
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        SegIndex2D.Init(BorderSeg);


        CandidateSegUV.clear();
        CandidateSegPriority.clear();

        //save the one that have been sampled or not
        std::vector<std::vector<int> > Sampled(DimX,std::vector<int>(DimY,-1));
        for (int Xi=0;Xi<DimX;Xi++)
            for (int Yi=0;Yi<DimY;Yi++)
            {
                Geo::Point2<ScalarType> CurrP=MeshBB.Min;
                CurrP.X+=SampleStep*Xi;
                CurrP.Y+=SampleStep*Yi;
                int FacesIn;
                Geo::Point3<ScalarType> BaryCoords;
                bool found=TriIndex2D.FirstTrianglesOverPoint(VertPosUV,Faces,CurrP,FacesIn,BaryCoords);

                if (found)
                {

                    assert(FacesIn>=0);
                    assert(FacesIn<FaceCurvUV.size());

                    //Geo::Point2<ScalarType> DirFlat=Get2DFlatDir(FaceCurvUV,FacesIn);
                    for (int d=0;d<2;d++)
                    {
                        Geo::Point3<ScalarType> DirSample3D=FaceCurvUV[FacesIn].D[d];
                        Geo::Point2<ScalarType> DirSample(DirSample3D.X,DirSample3D.Y);
                        //then sample the segment
                        Geo::Segment2<ScalarType>  SampledSeg(CurrP,CurrP);
                        ScalarType SampledPriority;


                        bool has_sampled=SampleSegment(VertPosUV,Faces,TriIndex2D,
                                                       BorderSeg,SegIndex2D,FaceCurvUV,
                                                       CurrP,DirSample,SampleStep,SampledSeg,
                                                       SampledPriority);

                        if (!has_sampled)continue;
                        //should have been extended
                        assert(SampledSeg.P(0)!=CurrP);
                        assert(SampledSeg.P(1)!=CurrP);

                        CandidateSegUV.push_back(SampledSeg);
                        CandidateSegPriority.push_back(SampledPriority);
                        Sampled[Xi][Yi]=CandidateSegUV.size()-1;
                    }
                }
            }

        //        //then extend to neighbours
        //        for (int Xi=0;Xi<DimX;Xi++)
        //            for (int Yi=0;Yi<DimY;Yi++)
        //            {
        //                if (Sampled[Xi][Yi]!=-1)continue;
        //                //check neighbours
        //                for (int x=-1;x<=1;x++)
        //                    for (int y=-1;y<=1;y++)
        //                    {
        //                       int newXi=Xi+x;
        //                       int newYi=Yi+y;

        //                       if (newXi<0)continue;
        //                       if (newYi<0)continue;
        //                       if (newXi>=(int)Sampled.size())continue;
        //                       if (newYi>=(int)Sampled[newXi].size())continue;

        //                       if (Sampled[newXi][newYi]==-1)continue;

        //                       int IndexC=Sampled[newXi][newYi];
        //                       Geo::Segment2<ScalarType> SampledSeg=CandidateSegUV[IndexC];
        //                       ScalarType SampledPriority=CandidateSegPriority[IndexC];

        //                       Geo::Point2<ScalarType> CurrP0=MeshBB.Min;
        //                       CurrP0.X+=SampleStep*Xi;
        //                       CurrP0.Y+=SampleStep*Yi;

        //                       Geo::Point2<ScalarType> CurrP1=MeshBB.Min;
        //                       CurrP1.X+=SampleStep*newXi;
        //                       CurrP1.Y+=SampleStep*newYi;

        //                       Geo::Point2<ScalarType> PDiff=(CurrP1-CurrP0);
        //                       SampledSeg.P(0)=SampledSeg.P(0)+PDiff;
        //                       SampledSeg.P(1)=SampledSeg.P(1)+PDiff;
        //                       CandidateSegUV.push_back(SampledSeg);
        //                       CandidateSegPriority.push_back(SampledPriority);
        //                    }
        //            }
    }

    static void AddCandidatesByPriority(const std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
                                        const std::vector<ScalarType> &CandidateSegPriority,
                                        std::vector<Geo::Segment2<ScalarType> > &FilteredSeg,
                                        ScalarType SampleStep)
    {

        FilteredSeg.clear();

        assert(CandidateSegPriority.size()==CandidateSegUV.size());

        //        Geo::SegmentSpatialIndex2D<ScalarType> SegGrid;
        //        SegGrid.Init(CandidateSegUV);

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

                Geo::Point2<ScalarType> p0,p1;
                ScalarType Dist=ClosestPoint(CurrSeg,TestSeg,p0,p1);
                close_prev|=(Dist<SampleStep);
                //                ScalarType lambda;
                //                intersect_prev|=Intersect(CurrSeg,TestSeg,lambda);
                //                if (intersect_prev)break;

                //                ScalarType d0=(CurrSeg.P(0)-TestSeg.P(0)).Norm();
                //                ScalarType d1=(CurrSeg.P(0)-TestSeg.P(1)).Norm();
                //                ScalarType d2=(CurrSeg.P(1)-TestSeg.P(0)).Norm();
                //                ScalarType d3=(CurrSeg.P(1)-TestSeg.P(1)).Norm();
                //                ScalarType minD=std::min(d0,std::min(d1,std::min(d2,d3)));
                //                intersect_prev|=(minD<SampleStep);
            }
            if (!close_prev)
                FilteredSeg.push_back(CurrSeg);
        }
    }

    //    static void FindRulingCandidates(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                     const std::vector<std::vector<int> > &Faces,
    //                                     const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                     ScalarType SampleStep,
    //                                     std::vector<Geo::Segment2<ScalarType> > &CandidateSegUV,
    //                                     std::vector<ScalarType> &CandidateSegPriority)
    //    {
    //        //        //then initialize the grid
    //        //        Geo::TriangleSpatialIndex2D<ScalarType> Index2D;
    //        //        Index2D.Init(VertPosUV,Faces);

    //        //        //sample the cross field
    //        //        std::vector<std::vector<Field::CrossF<ScalarType> > > CrossGrid;

    //        //sample segments

    //        //add best one greedy

    //        //smoothx

    //    }


    //    static void QuadrangulateUV(const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                const std::vector<std::vector<int> > &Faces,
    //                                const std::vector<Field::CrossF<ScalarType> > &FaceCurvUV,
    //                                std::vector<Geo::Point2<ScalarType> > &QuadVertPosUV,
    //                                std::vector<std::vector<int> > &QuadConnectivity)
    //    {
    //        ScalarType minDelta=0.00000001;
    //        Eigen::MatrixXi F;
    //        typename EigenInterface<ScalarType>::MatrixXm Vf;

    //        EigenInterface<ScalarType>::GetTriMeshData(VertPosUV,Faces,F,Vf);
    //        Eigen::MatrixXd V = Vf.template cast<double>();

    //        Geo::Box2<ScalarType> MeshBB;
    //        MeshBB.Init(VertPosUV);

    //        //get the field
    //        int num_entries=FaceCurvUV.size();
    //        Eigen::MatrixXd z_min(num_entries, 2);
    //        Eigen::MatrixXd z_max(num_entries, 2);
    //        for (size_t i=0;i<FaceCurvUV.size();i++)
    //        {
    //            Geo::Point3<ScalarType> D0=FaceCurvUV[i].D[0]*std::max(FaceCurvUV[i].K[0],minDelta);
    //            Geo::Point3<ScalarType> D1=FaceCurvUV[i].D[1]*std::max(FaceCurvUV[i].K[1],minDelta);

    //            if (D1.Norm()>D1.Norm())
    //                std::swap(D0,D1);

    //            z_min(i, 0) = D0.X;
    //            z_min(i, 1) = D0.Y;
    //            z_max(i, 0) = D1.X;
    //            z_max(i, 1) = D1.Y;
    //        }

    //        // build accelerator structure
    //        std::vector<int> face_ids(F.rows());
    //        for (int i = 0; i < F.rows(); i++) {
    //            face_ids[i] = i;
    //        }
    //        Accelerator A(V, F, face_ids);

    //        // trace vector fields
    //        std::vector<Line> min_trace;
    //        IntegrateLines(V, F, z_min, min_trace, A);

    //        std::cout<<"Num Lines:"<<min_trace.size()<<std::endl;

    //        // filter traces by quality
    //        std::vector<Line> filtered_min_trace;
    //        FilterLines(V, F, min_trace, filtered_min_trace, A);

    //        // quadrangulate
    //        Eigen::MatrixXd qV;
    //        Eigen::MatrixXi qF;
    //        Quadrangulate(filtered_min_trace, qV, qF);

    //        //then retrieve vertices in 2D
    //        QuadVertPosUV.clear();
    //        QuadConnectivity.clear();

    //        //copy results back to mesh
    //        QuadVertPosUV.resize(qV.rows());
    //        for (int i=0; i<(int)qV.rows(); i++)
    //        {
    //            QuadVertPosUV[i].X = qV(i,0);
    //            QuadVertPosUV[i].Y = qV(i,1);
    //        }

    //        //copy back faces
    //        QuadConnectivity.resize(qF.rows());
    //        for (int i=0; i<(int)qF.rows(); i++)
    //        {
    //            assert(qF.cols()==4);
    //            QuadConnectivity[i].resize(4,-1);
    //            QuadConnectivity[i][0]=qF(i,0);
    //            QuadConnectivity[i][0]=qF(i,1);
    //            QuadConnectivity[i][0]=qF(i,2);
    //            QuadConnectivity[i][0]=qF(i,3);
    //        }
    //    }


public:

    static void RefinePatch(std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                            std::vector<Geo::Point2<ScalarType> > &VertPosUV,
                            std::vector<std::vector<int> > &Connectivity,
                            const std::vector<Field::CrossF<ScalarType> > &CrossUV,
                            const ScalarType StepSize,
                            std::vector<std::pair<int,int> > &NewEdges)
    {
        //MICHAEL VERSION
        // //quadrangulate in UV
        // QuadrangulateUV(VertPosUV,Connectivity,CrossUV,VertPosQuadUV,ConnectivityQuad);
        // //then retrieve the positions in 3D

        //compute the bounding box
        Geo::Box2<ScalarType> MeshBB;
        MeshBB.Init(VertPosUV);
        //find candidates
        std::vector<Geo::Segment2<ScalarType> > CandidateSegUV;
        std::vector<ScalarType> CandidateSegPriority;
        std::vector<Geo::Segment2<ScalarType> > SampledSeg;

        FindRulingCandidates(VertPosUV,Connectivity,CrossUV,StepSize,
                             CandidateSegUV,CandidateSegPriority);

        assert(CandidateSegUV.size()==CandidateSegPriority.size());
        assert(CandidateSegUV.size()>=3);

        std::cout<<"Sampled "<<CandidateSegUV.size()<<" candidates"<<std::endl;

        //add one by one by priority
        std::vector<Geo::Segment2<ScalarType> > FilteredSeg;
        AddCandidatesByPriority(CandidateSegUV,CandidateSegPriority,FilteredSeg,StepSize);

        std::cout<<"After Filtering "<<FilteredSeg.size()<<" candidates"<<std::endl;

        SampledSeg.insert(SampledSeg.end(),FilteredSeg.begin(),FilteredSeg.end());

        std::vector<std::vector<Geo::Point2<ScalarType> > >  PolyL;
        for (size_t i=0;i<SampledSeg.size();i++)
        {
            PolyL.resize(PolyL.size()+1);
            PolyL.back().push_back(SampledSeg[i].P(0));
            PolyL.back().push_back(SampledSeg[i].P(1));
        }

        RefineMesh<ScalarType>::SplitMeshWithUVPolylines(VertPos3D,VertPosUV,
                                                         Connectivity,PolyL,
                                                         NewEdges,0,false);

    }

};
#endif
