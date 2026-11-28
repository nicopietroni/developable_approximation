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
#include <Space_Query/point_grid_3D.h>

#include <mesh_refine.h>
#include <mesh_functions.h>
#include <mesh_sampling.h>
#include <triangle2.h>
#include <connectivity.h>
#include <segment2.h>
#include <segment3.h>
#include <cross_field_functions.h>
#include <vector>
#include "IO/io_obj.h"
#include "stochastic_ruling_sampler.h"
//#include "boundary_align_ruling_sampler.h"
#include "general_functions_ruling_sampler.h"
#include "boundary_distance_field_ruling_sampler.h"

// #define USE_GUROBI
#ifdef USE_GUROBI
#include <include/gurobi_c++.h>
#endif

#define MINSAMPLE_POINTS 10
#define MINSAMPLE_SEGS 3
#define MAX_ATTEMPT 4
#define LENGHT_SAMPLE 10

template <class ScalarType>
class DevelopablePatch
{

    // //    //LAST VERSION
    // static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg0,
    //                              const Geo::Segment2<ScalarType> &seg1)
    // {
    //     ScalarType D0S0 = Geo::Distance(seg0.P(0), seg1);
    //     ScalarType D1S0 = Geo::Distance(seg0.P(1), seg1);
    //     ScalarType D0 = std::max(D0S0, D1S0);
    //     ScalarType D0S1 = Geo::Distance(seg1.P(0), seg0);
    //     ScalarType D1S1 = Geo::Distance(seg1.P(1), seg0);
    //     ScalarType D1 = std::max(D0S1, D1S1);
    //     return (std::min(D0, D1));
    // }

    // static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg_test,
    //                              const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    // {
    //     ScalarType minD = std::numeric_limits<ScalarType>::max();
    //     for (size_t i = 0; i < SegSet.size(); i++)
    //         minD = std::min(minD, MaxSegDist(seg_test, SegSet[i]));
    //     return minD;
    // }

    // static bool IntersectSeg(const Geo::Segment2<ScalarType> &seg_test,
    //                          const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    // {
    //     ScalarType lambda = 0;
    //     for (size_t i = 0; i < SegSet.size(); i++)
    //         if (Geo::Intersect(seg_test, SegSet[i], lambda))
    //             return true;
    //     return false;
    // }

    // static ScalarType DistanceSeg(const Geo::Segment2<ScalarType> &Seg0,
    //                               const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    // {
    //     ScalarType minD = std::numeric_limits<ScalarType>::max();
    //     for (size_t i = 0; i < SegSet.size(); i++)
    //     {
    //         Geo::Point2<ScalarType> p0, p1;
    //         ScalarType Dist = ClosestPoint(Seg0, SegSet[i], p0, p1);
    //         minD = std::min(minD, Dist);
    //     }
    //     return (minD);
    // }

    // static Geo::Point2<ScalarType> InterpolateDir(const Geo::Point2<ScalarType> &Dir0,
    //                                               const Geo::Point2<ScalarType> &Dir1,
    //                                               const ScalarType &delta)
    // {
    //     Geo::Point2<ScalarType> Dir0N = Dir0;
    //     Geo::Point2<ScalarType> Dir1N = Dir1;
    //     Dir0N.Normalize();
    //     Dir1N.Normalize();
    //     assert(delta >= 0);
    //     assert(delta <= 1);

    //     // std::cout<<"Cross:"<<Geo::Cross(Dir0N,Dir1N)<<std::endl;
    //     // assert(Geo::Cross(Dir0N,Dir1N)>0);

    //     //        ScalarType Angle0=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);//Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);
    //     //        ScalarType Angle1=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir1N);
    //     //        if (Geo::Cross(Dir0N,Dir1N)<0)
    //     //            std::swap(Dir0N,Dir1N);

    //     ScalarType AngleDiff = Geo::AngleRad(Dir0N, Dir1N);
    //     // ScalarType AngleDiff=-Geo::PositiveAngleRad(Dir0N,Dir1N);
    //     ScalarType AngleRot = AngleDiff * (1 - delta);
    //     //  ScalarType AngleDiff0=Geo::PositiveAngleRad(Dir0N,Dir1N);
    //     //        ScalarType AngleDiff1=Geo::PositiveAngleRad(Dir1N,Dir0N);
    //     // std::cout<<"Sum:"<<AngleDiff0+AngleDiff1<<std::endl;
    //     // ScalarType AngleInterp=Angle1+(delta*AngleDiff1);
    //     // Geo::Point2<ScalarType> Interp_dir=Geo::Point2<ScalarType>(cos(AngleInterp),sin(AngleInterp));
    //     // Geo::Point2<ScalarType> Interp_dir=Dir0N*delta+Dir1*(1-delta);
    //     Geo::Point2<ScalarType> Interp_dir;
    //     Interp_dir.X = Dir0N.X * std::cos(AngleRot) - Dir0N.Y * std::sin(AngleRot);
    //     Interp_dir.Y = Dir0N.X * std::sin(AngleRot) + Dir0N.Y * std::cos(AngleRot);
    //     return Interp_dir;
    // }

    // static void AddGreedyByDist(const Geo::Segment2<ScalarType> &Seg0,
    //                             const Geo::Segment2<ScalarType> &Seg1,
    //                             const ScalarType &TargetD,
    //                             std::vector<Geo::Segment2<ScalarType>> &CandidateSeg)
    // {
    //     std::vector<bool> Selected(CandidateSeg.size(), false);
    //     std::vector<bool> Discarded(CandidateSeg.size(), false);
    //     std::vector<Geo::Segment2<ScalarType>> TestSeg;
    //     std::vector<Geo::Segment2<ScalarType>> TestSeg0;
    //     TestSeg0.push_back(Seg0);
    //     TestSeg0.push_back(Seg1);

    //     // find the first one
    //     ScalarType maxDist0 = 0;
    //     int bestIdx0 = -1;
    //     for (int i = 0; i < (int)CandidateSeg.size(); i++)
    //     {
    //         ScalarType CurrD = MaxSegDist(CandidateSeg[i], TestSeg0);
    //         if (CurrD < maxDist0)
    //             continue;
    //         bestIdx0 = i;
    //         maxDist0 = CurrD;
    //     }
    //     assert(bestIdx0 >= 0);
    //     Selected[bestIdx0] = true;
    //     TestSeg.push_back(CandidateSeg[bestIdx0]);

    //     // find the first one
    //     bool has_added = false;
    //     do
    //     {
    //         // get the next to add
    //         ScalarType maxDist = 0;
    //         int bestIdx = -1;

    //         has_added = false;
    //         for (int i = 0; i < (int)CandidateSeg.size(); i++)
    //         {
    //             if (Selected[i])
    //                 continue;
    //             if (Discarded[i])
    //                 continue;
    //             ScalarType CurrD = MaxSegDist(CandidateSeg[i], TestSeg); // DistanceSeg(CandidateSeg[i],TestSeg);//
    //             if (CurrD < TargetD)
    //             {
    //                 Discarded[i] = true;
    //                 continue;
    //             }
    //             if (CurrD < maxDist)
    //                 continue;
    //             if (IntersectSeg(CandidateSeg[i], TestSeg))
    //             {
    //                 Discarded[i] = true;
    //                 continue;
    //             }

    //             bestIdx = i;
    //             maxDist = CurrD;
    //         }

    //         // std::cout<<"DIst:"<<maxDist<<std::endl;
    //         // std::cout<<"bestIdx:"<<bestIdx<<std::endl;
    //         // std::cout<<"Target D:"<<TargetD<<std::endl;

    //         if ((bestIdx != -1) && (maxDist > TargetD))
    //         // if (bestIdx!=-1)
    //         {
    //             Selected[bestIdx] = true;
    //             TestSeg.push_back(CandidateSeg[bestIdx]);
    //             has_added = true;
    //         }

    //     } while (has_added);

    //     std::vector<Geo::Segment2<ScalarType>> Filtered_Seg;
    //     for (size_t i = 0; i < Selected.size(); i++)
    //     {
    //         if (!Selected[i])
    //             continue;
    //         Filtered_Seg.push_back(CandidateSeg[i]);
    //     }
    //     //        std::cout<<"Initial:"<<CandidateSeg.size()<<std::endl;
    //     //        std::cout<<"Filtered:"<<Filtered_Seg.size()<<std::endl;
    //     CandidateSeg = Filtered_Seg;
    // }

    // static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
    //                                                               const Geo::Segment2<ScalarType> &Seg1,
    //                                                               const ScalarType &delta)
    // {
    //     assert(delta >= 0);
    //     assert(delta <= 1);
    //     Geo::Point2<ScalarType> Dir0 = Seg0.P(1) - Seg0.P(0);
    //     Geo::Point2<ScalarType> Dir1 = Seg1.P(0) - Seg1.P(1);
    //     Dir0.Normalize();
    //     Dir1.Normalize();

    //     ScalarType delta_interp = delta;
    //     if (Geo::Cross(Dir0, Dir1) < 0)
    //     {
    //         std::swap(Dir0, Dir1);
    //         delta_interp = 1 - delta_interp;
    //     }
    //     return InterpolateDir(Dir0, Dir1, delta_interp);
    // }

    // static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
    //                                                               const Geo::Segment2<ScalarType> &Seg1,
    //                                                               const Geo::Point2<ScalarType> &Pos)
    // {
    //     ScalarType Dist0 = Geo::Distance(Seg0, Pos);
    //     ScalarType Dist1 = Geo::Distance(Seg1, Pos);

    //     ScalarType Cross0 = Geo::Cross((Seg0.P(1) - Seg0.P(0)), (Pos - Seg0.P(0)));
    //     ScalarType Cross1 = Geo::Cross((Seg1.P(1) - Seg1.P(0)), (Pos - Seg1.P(0)));

    //     ScalarType delta = 0.5;

    //     if ((Cross0 < 0) && (Cross1 > 0))
    //         delta = 0;

    //     if ((Cross0 > 0) && (Cross1 > 0))
    //         delta = 1 - Dist0 / (Dist0 + Dist1);

    //     if ((Cross0 > 0) && (Cross1 < 0))
    //         delta = 1;

    //     if ((Cross0 < 0) && (Cross1 < 0))
    //         delta = 1 - Dist0 / (Dist0 + Dist1);
    //     // assert(0);

    //     return (InterpolateDirFromSideSegments(Seg0, Seg1, delta));
    // }

    // static void SampleSegmentGenPos(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                                 const std::vector<std::vector<int>> &Faces,
    //                                 const ScalarType StepSize,
    //                                 std::vector<Geo::Point2<ScalarType>> &Samples)
    // {
    //     Samples.clear();

    //     std::vector<Geo::Point2<ScalarType>> AllSamples;
    //     for (size_t i = 0; i < Faces.size(); i++)
    //     {
    //         int IndexV0 = Faces[i][0];
    //         int IndexV1 = Faces[i][1];
    //         int IndexV2 = Faces[i][2];
    //         Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
    //         Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
    //         Geo::Point2<ScalarType> P2 = VertPosUV[IndexV2];
    //         Geo::Point2<ScalarType> BaryP = (P0 + P1 + P2) / 3;
    //         AllSamples.push_back(BaryP);
    //     }
    //     if (StepSize == 0)
    //     {
    //         Samples = AllSamples;
    //         return;
    //     }

    //     ScalarType currRadius = StepSize;
    //     std::vector<int> Selected;
    //     do
    //     {
    //         Selected.clear();
    //         Geo::MeshSampling<ScalarType>::SampleRadiusUV(AllSamples, currRadius, Selected);
    //         currRadius /= 2;
    //     } while ((Selected.size() != AllSamples.size()) && (Selected.size() < MINSAMPLE_POINTS));

    //     for (size_t i = 0; i < Selected.size(); i++)
    //     {
    //         int IndexS = Selected[i];
    //         assert(IndexS >= 0);
    //         assert(IndexS < AllSamples.size());
    //         Samples.push_back(AllSamples[IndexS]);
    //     }
    // }

    // static void DeriveSegments(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                            // const std::vector<std::vector<int> > &Faces,
    //                            std::vector<Geo::Point2<ScalarType>> &InitSamples,
    //                            const Geo::Segment2<ScalarType> &Seg0,
    //                            const Geo::Segment2<ScalarType> &Seg1,
    //                            const ScalarType StepSize,
    //                            const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                            const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                            std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    // {
    //     // Get the current time point
    //     //        auto start_time = std::chrono::high_resolution_clock::now();

    //     SampledSeg.clear();

    //     Geo::Box2<ScalarType> UVBox;
    //     UVBox.Init(VertPosUV);

    //     for (size_t i = 0; i < InitSamples.size(); i++)
    //     {
    //         Geo::Point2<ScalarType> BaryP = InitSamples[i]; //(P0+P1+P2)/3;
    //         Geo::Point2<ScalarType> Dir = InterpolateDirFromSideSegments(Seg0, Seg1, BaryP);
    //         Dir.Normalize();
    //         Dir = Dir * UVBox.Diag();
    //         Geo::Point2<ScalarType> EndP0, EndP1;
    //         int SegIdx;
    //         bool found0 = SegIndex2D.FirstInteresect(BorderSeg, BaryP, Dir, SegIdx, EndP0);
    //         bool found1 = SegIndex2D.FirstInteresect(BorderSeg, BaryP, -Dir, SegIdx, EndP1);
    //         assert(found0);
    //         assert(found1);
    //         SampledSeg.push_back(Geo::Segment2<ScalarType>(EndP0, EndP1));
    //     }

    //     //        // Get the current time point again
    //     //        auto end_time0 = std::chrono::high_resolution_clock::now();

    //     //        // Calculate the duration between the two time points
    //     //        auto duration0 = std::chrono::duration_cast<std::chrono::milliseconds>(end_time0 - start_time);

    //     //        // Print the result
    //     //        std::cout << "Time elapsed: 0 " << duration0.count() << " milliseconds" << std::endl;

    //     AddGreedyByDist(Seg0, Seg1, StepSize, SampledSeg);
    //     // std::cout<<"Sampled Segs:"<<SampledSeg.size()<<std::endl;
    //     //         auto end_time1 = std::chrono::high_resolution_clock::now();

    //     //        // Calculate the duration between the two time points
    //     //        auto duration1 = std::chrono::duration_cast<std::chrono::milliseconds>(end_time1 - end_time0);

    //     //        // Print the result
    //     //        std::cout << "Time elapsed: 1 " << duration1.count() << " milliseconds" << std::endl;
    // }

    static std::pair<int, int> GetCornerSide(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                             const std::vector<int> &CornersIDX,
                                             const int IndexSide)
    {
        std::pair<int, int> EdgeC(-1, -1);
        assert(IndexSide >= 0);
        assert(IndexSide < CornersIDX.size());
        int NumSides = CornersIDX.size();
        EdgeC.first = CornersIDX[IndexSide];
        EdgeC.second = CornersIDX[(IndexSide + 1) % NumSides];
        return EdgeC;
    }

    static std::pair<int, int> GetCornerSideVert(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                                 const std::vector<int> &CornersIDX,
                                                 const int IndexCorn)
    {
        std::pair<int, int> EdgeC(-1, -1);
        assert(IndexCorn >= 0);
        assert(IndexCorn < CornersIDX.size());
        int NumSides = CornersIDX.size();
        EdgeC.first = CornersIDX[(IndexCorn + NumSides - 1) % NumSides];
        EdgeC.second = CornersIDX[(IndexCorn + 1) % NumSides];
        return EdgeC;
    }

    static Geo::Segment2<ScalarType> GetSegmentSide(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                                    const std::vector<int> &CornersIDX,
                                                    const int IndexSide)
    {
        assert(IndexSide >= 0);
        assert(IndexSide < CornersIDX.size());
        int NumSides = CornersIDX.size();
        int C0 = CornersIDX[IndexSide];
        int C1 = CornersIDX[(IndexSide + 1) % NumSides];
        Geo::Point2<ScalarType> P0 = VertPosUV[C0];
        Geo::Point2<ScalarType> P1 = VertPosUV[C1];
        //        if (P1<P0)
        //            std::swap(P0,P1);
        Geo::Segment2<ScalarType> SideSeg(P0, P1);
        return SideSeg;
    }

    static Geo::Segment2<ScalarType> GetSegmentVert(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                                    const std::vector<int> &CornersIDX,
                                                    const int IndexCorn)
    {
        assert(IndexCorn >= 0);
        assert(IndexCorn < CornersIDX.size());
        int NumSides = CornersIDX.size();
        int C0 = CornersIDX[(IndexCorn + NumSides - 1) % NumSides];
        int C1 = CornersIDX[(IndexCorn + 1) % NumSides];
        Geo::Point2<ScalarType> P0 = VertPosUV[C0];
        Geo::Point2<ScalarType> P1 = VertPosUV[C1];
        //        if (P1<P0)
        //            std::swap(P0,P1);
        // move on the vertex
        //        Geo::Point2<ScalarType> Dir=P0-P1;
        //        ScalarType L=Dir.Norm();
        //        Dir.Normalize();

        //        int C=CornersIDX[IndexCorn];
        //        Geo::Point2<ScalarType> P=VertPosUV[C];
        //        P0=P+Dir*L;
        //        P1=P-Dir*L;
        Geo::Segment2<ScalarType> SideSeg(P0, P1);
        return SideSeg;
    }

    // static void InitBorderSearch(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                              const std::vector<std::vector<int>> &Faces,
    //                              std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                              Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    // {
    //     BorderSeg.clear();
    //     // initialize the grid with borders
    //     std::vector<std::pair<int, int>> BorderE;
    //     Geo::getBorderEdges(Faces, BorderE);

    //     for (size_t i = 0; i < BorderE.size(); i++)
    //     {
    //         int IndexV0 = BorderE[i].first;
    //         int IndexV1 = BorderE[i].second;
    //         assert(IndexV0 >= 0);
    //         assert(IndexV1 >= 0);
    //         assert(IndexV0 < VertPosUV.size());
    //         assert(IndexV1 < VertPosUV.size());
    //         Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
    //         Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
    //         BorderSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
    //     }
    //     SegIndex2D.Init(BorderSeg);
    // }

    // static void InitBorderSearch(const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
    //                              const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                              const std::vector<std::vector<int>> &Faces,
    //                              std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                              std::vector<Geo::Segment2<ScalarType>> &BorderSeg3D,
    //                              Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D)
    // {
    //     BorderSeg.clear();
    //     // initialize the grid with borders
    //     std::vector<std::pair<int, int>> BorderE;
    //     Geo::getBorderEdges(Faces, BorderE);

    //     for (size_t i = 0; i < BorderE.size(); i++)
    //     {
    //         int IndexV0 = BorderE[i].first;
    //         int IndexV1 = BorderE[i].second;
    //         assert(IndexV0 >= 0);
    //         assert(IndexV1 >= 0);
    //         assert(IndexV0 < VertPosUV.size());
    //         assert(IndexV1 < VertPosUV.size());

    //         Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
    //         Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
    //         BorderSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));

    //         Geo::Point2<ScalarType> P3D0 = VertPos3D[IndexV0];
    //         Geo::Point2<ScalarType> P3D1 = VertPos3D[IndexV1];
    //         BorderSeg3D.push_back(Geo::Segment3<ScalarType>(P3D0, P3D0));
    //     }
    //     SegIndex2D.Init(BorderSeg);
    // }

public:
    // typedef enum SampleType
    // {
    //     STStochastic,
    //     STBBorderDist
    // };

    // static void SplitSegBoundary(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                              const std::vector<std::vector<int>> &Faces,
    //                              const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                              const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
    //                              std::vector<Geo::Segment2<ScalarType>> &CandidateSeg)
    // {
    //     // initialize search data structures

    //     std::vector<Geo::Segment2<ScalarType>> FinalSeg;

    //     // std::cout<<"total "<<CandidateSeg.size()<<std::endl;
    //     for (size_t i = 0; i < CandidateSeg.size(); i++)
    //     {
    //         Geo::Segment2<ScalarType> test_seg = CandidateSeg[i];
    //         Geo::Point2<ScalarType> P0 = test_seg.P(0);
    //         Geo::Scale(test_seg, 1.01);

    //         std::vector<int> IntSegIdx;
    //         std::vector<Geo::Point2<ScalarType>> IntSegPos;
    //         SegIndex2D.InteresectSeg(BorderSeg, test_seg, IntSegIdx, IntSegPos);

    //         // then sort from forst to last
    //         // std::cout<<"Int size:"<<IntSegPos.size()<<std::endl;

    //         if (IntSegPos.size() == 0)
    //             continue;
    //         if ((IntSegPos.size() % 2) == 1)
    //             continue;
    //         // std::cout<<"DEDE"<<std::endl;
    //         // assert(IntSegPos.size()>=2);

    //         std::vector<std::pair<ScalarType, Geo::Point2<ScalarType>>> DistPos;
    //         for (size_t j = 0; j < IntSegPos.size(); j++)
    //         {
    //             ScalarType Dist = (P0 - IntSegPos[j]).Norm();
    //             DistPos.push_back(std::pair<ScalarType, Geo::Point2<ScalarType>>(Dist, IntSegPos[j]));
    //         }
    //         std::sort(DistPos.begin(), DistPos.end());

    //         for (size_t j = 0; j < DistPos.size() - 1; j++)
    //         {

    //             Geo::Point2<ScalarType> P0 = DistPos[j].second;
    //             Geo::Point2<ScalarType> P1 = DistPos[j + 1].second;
    //             Geo::Point2<ScalarType> AvgPos = (P0 + P1) / 2;
    //             int FacesIn;
    //             Geo::Point3<ScalarType> BaryCoords;
    //             bool IsInAvg = TriIndex2D.FirstTrianglesOverPoint(VertPosUV, Faces, AvgPos, FacesIn, BaryCoords);

    //             if (IsInAvg)
    //                 FinalSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
    //         }
    //     }
    //     // std::cout<<"Num Fin Seg:"<<FinalSeg.size()<<std::endl;
    //     CandidateSeg = FinalSeg;
    // }

    static void SampleParallelAtAngle(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                      const std::vector<std::vector<int>> &Faces,
                                      const ScalarType StepSize, const ScalarType Angle,
                                      const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                                      const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                                      const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                      std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)
    {
        Geo::Point2<ScalarType> DirTrace(cos(Angle), sin(Angle));
        Geo::Point2<ScalarType> DirMov(cos(Angle + M_PI / 2), sin(Angle + M_PI / 2));
        DirMov.Normalize();
        DirTrace.Normalize();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        Geo::Point2<ScalarType> Center = UVBox.Center();
        ScalarType LenghtMax = UVBox.Diag() / 2;
        Geo::Point2<ScalarType> StartP = Center - DirMov * LenghtMax;
        int StepNum = ceil((LenghtMax * 2) / StepSize);

        SegmentsGroups.clear();
        for (int s = 0; s < StepNum; s++)
        {
            Geo::Point2<ScalarType> P0 = StartP - DirTrace * LenghtMax;
            Geo::Point2<ScalarType> P1 = StartP + DirTrace * LenghtMax;
            Geo::Segment2<ScalarType> Seg(P0, P1);
            SegmentsGroups.push_back(Seg);
            StartP += (DirMov * (2 * StepSize));
        }

        RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, SegIndex2D, TriIndex2D, SegmentsGroups);
    }

    // static void SampleParallelAtDir(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
    //                                 const std::vector<std::vector<int>> &Faces,
    //                                 const ScalarType StepSize,
    //                                 Geo::Point2<ScalarType> Dir,
    //                                 const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
    //                                 const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
    //                                 const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
    //                                 std::vector<Geo::Segment2<ScalarType>> &SegmentsGroups)
    // {
    //     Geo::Point2<ScalarType> DirTrace = Dir;
    //     Geo::Point2<ScalarType> DirMov = Geo::Orthogonal(DirTrace);
    //     DirMov.Normalize();
    //     DirTrace.Normalize();

    //     Geo::Box2<ScalarType> UVBox;
    //     UVBox.Init(VertPosUV);
    //     Geo::Point2<ScalarType> Center = UVBox.Center();
    //     ScalarType LenghtMax = UVBox.Diag() / 2;
    //     Geo::Point2<ScalarType> StartP = Center - DirMov * LenghtMax;
    //     int StepNum = ceil((LenghtMax * 2) / StepSize);

    //     SegmentsGroups.clear();
    //     for (int s = 0; s < StepNum; s++)
    //     {
    //         Geo::Point2<ScalarType> P0 = StartP - DirTrace * LenghtMax;
    //         Geo::Point2<ScalarType> P1 = StartP + DirTrace * LenghtMax;
    //         Geo::Segment2<ScalarType> Seg(P0, P1);
    //         SegmentsGroups.push_back(Seg);
    //         StartP += (DirMov * (2 * StepSize));
    //     }

    //     RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, SegIndex2D, TriIndex2D, SegmentsGroups);
    // }

    static void SampleSegGroupsNoCorners(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                         const std::vector<std::vector<int>> &Faces,
                                         const ScalarType StepSize,
                                         const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                         std::vector<std::vector<Geo::Segment2<ScalarType>>> &SegmentsGroups)
    {
        // Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        RulingFunctions<ScalarType>::InitBorderSearch(VertPosUV, Faces, BorderSeg, SegIndex2D);

        int IntervalAngle = 10;
        ScalarType AngleStep = M_PI / (ScalarType)IntervalAngle;
        SegmentsGroups.clear();
        for (size_t i = 0; i < IntervalAngle; i++)
        {
            // std::cout<<"step A"<<std::endl;
            SegmentsGroups.resize(SegmentsGroups.size() + 1);
            SampleParallelAtAngle(VertPosUV, Faces, StepSize, AngleStep * i,
                                  BorderSeg, SegIndex2D, TriIndex2D,
                                  SegmentsGroups.back());
        }
    }
    static void SampleSegGroupsTwoCorners(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                          const std::vector<std::vector<int>> &Faces,
                                          const std::vector<int> &CornersIDX,
                                          const ScalarType StepSize,
                                          const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                          std::vector<std::vector<Geo::Segment2<ScalarType>>> &SegmentsSide,
                                          std::vector<std::vector<Geo::Segment2<ScalarType>>> &SegmentsGroups)
    {
        assert(CornersIDX.size() == 2);
        int IndexV0 = CornersIDX[0];
        int IndexV1 = CornersIDX[1];

        Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
        Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
        Geo::Point2<ScalarType> Dir0 = P1 - P0;

        Dir0.Normalize();
        Geo::Point2<ScalarType> Dir1 = Geo::Orthogonal(Dir0);

        // Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        RulingFunctions<ScalarType>::InitBorderSearch(VertPosUV, Faces, BorderSeg, SegIndex2D);

        SegmentsSide.clear();
        SegmentsSide.resize(2);
        SegmentsSide[0].push_back(Geo::Segment2<ScalarType>(P0, P1));
        SegmentsSide[1].push_back(Geo::Segment2<ScalarType>(P0, P1));

        SegmentsGroups.resize(2);
        RulingFunctions<ScalarType>::SampleParallelAtDir(VertPosUV, Faces, StepSize, Dir0,
                                                         BorderSeg, SegIndex2D, TriIndex2D,
                                                         SegmentsGroups[0]);
        RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, 
                                                      SegIndex2D, TriIndex2D, 
                                                      SegmentsGroups[0]);

        RulingFunctions<ScalarType>::SampleParallelAtDir(VertPosUV, Faces, StepSize, Dir1,
                                                         BorderSeg, SegIndex2D, TriIndex2D,
                                                         SegmentsGroups[1]);
        RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, BorderSeg, 
                                                      SegIndex2D, TriIndex2D, 
                                                      SegmentsGroups[1]);
    }

    static void SampleSegGroups(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                const std::vector<std::vector<int>> &Faces,
                                const std::vector<int> &CornersIDX,
                                const ScalarType StepSize,
                                std::vector<std::vector<Geo::Segment2<ScalarType>>> &SegmentsSide,
                                std::vector<std::vector<Geo::Segment2<ScalarType>>> &SegmentsGroups,
                                SampleType SType)
    {
        assert(CornersIDX.size() > 2); // need to be adressed later
        SegmentsGroups.clear();

        // Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        RulingFunctions<ScalarType>::InitBorderSearch(VertPosUV, Faces, BorderSeg, SegIndex2D);

        // // sample points
        // std::vector<Geo::Point2<ScalarType>> Samples;
        // SampleSegmentGenPos(VertPosUV, Faces, 0, Samples);

        // std::cout<<"Corner Size:"<<CornersIDX.size()<<std::endl;
        // std::cout<<"Sampled Inital points:"<<Samples.size()<<std::endl;
        // get the combinations of side side
        std::set<std::pair<int, int>> SideToSideSet;
        std::set<std::pair<int, int>> SideToVertSet;

        // even only add side to side
        for (int i = 0; i < (int)CornersIDX.size(); i++)
            for (int j = 0; j < (int)CornersIDX.size(); j++)
            {
                int Diff0 = fabs(i - j);
                int L = CornersIDX.size();
                int Diff = std::min(Diff0, L - Diff0);
                if (Diff < 2)
                    continue;
                std::pair<int, int> Key(i, j); // std::min(i,j),std::max(i,j));
                SideToSideSet.insert(Key);
            }

        std::vector<std::pair<int, int>> SideToSide(SideToSideSet.begin(), SideToSideSet.end());

        //        for (size_t i=0;i<SideToSide.size();i++)
        //            std::cout<<SideToSide[i].first<<","<<SideToSide[i].second<<std::endl;

        // get the combinations of side vert
        // if (CornersIDX.size()==3)//((CornersIDX.size()%2)==1)
        if ((CornersIDX.size() % 2) == 1)
        {
            for (int i = 0; i < (int)CornersIDX.size(); i++)
            {
                int L = CornersIDX.size();
                int index0 = i;
                int index1 = (index0 + CornersIDX.size() / 2 + 1);
                index1 = index1 % L;
                std::pair<int, int> Key(index0, index1);
                SideToVertSet.insert(Key);
            }
        }

        std::vector<std::pair<int, int>> SideToVert(SideToVertSet.begin(), SideToVertSet.end());

        for (size_t i = 0; i < SideToSide.size(); i++)
        {
            int IndexS0 = SideToSide[i].first;
            int IndexS1 = SideToSide[i].second;
            Geo::Segment2<ScalarType> S0 = GetSegmentSide(VertPosUV, CornersIDX, IndexS0);
            Geo::Segment2<ScalarType> S1 = GetSegmentSide(VertPosUV, CornersIDX, IndexS1);

            SegmentsGroups.resize(SegmentsGroups.size() + 1);
            SegmentsSide.resize(SegmentsSide.size() + 1);
            ScalarType CurrR = StepSize;
            int step = 0;

            std::pair<int, int> EdgeP0 = GetCornerSide(VertPosUV, CornersIDX, IndexS0);
            std::pair<int, int> EdgeP1 = GetCornerSide(VertPosUV, CornersIDX, IndexS1);

            if (SType == STStochastic)
            {
                do
                {
                    // std::vector<Geo::Segment2<ScalarType>> SampledSeg;
                    // BAlignRulingSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, EdgeP0, EdgeP1, CurrR, SampledSeg);

                    StochasticSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, EdgeP0, EdgeP1,
                                                                  CurrR, BorderSeg, SegIndex2D,
                                                                  SegmentsGroups.back());

                    // DeriveSegments(VertPosUV,Samples,S0,S1,CurrR,BorderSeg,SegIndex2D,SegmentsGroups.back());
                    CurrR /= 2;
                    step++;
                } while ((SegmentsGroups.back().size() < MINSAMPLE_SEGS) && (step < MAX_ATTEMPT));
            }

            // if (SType == STBoundAlign)
            // {
            //     BAlignRulingSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, CornersIDX,
            //                                                     EdgeP0, EdgeP1, CurrR, SegmentsGroups.back());
            // }
            if (SType == STBBorderDist)
            {
                BDistanceRulingSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, CornersIDX,
                                                                   EdgeP0, EdgeP1, CurrR, SegmentsGroups.back());
            }
            SegmentsSide.back().push_back(S0);
            SegmentsSide.back().push_back(S1);
        }

        for (size_t i = 0; i < SideToVert.size(); i++)
        {

            int IndexS = SideToVert[i].first;
            int IndexV = SideToVert[i].second;
            // std::cout<<"Checikig side Side:"<<IndexS<<" IndexV:"<<IndexV<<std::endl;
            Geo::Segment2<ScalarType> S0 = GetSegmentSide(VertPosUV, CornersIDX, IndexS);
            Geo::Segment2<ScalarType> S1 = GetSegmentVert(VertPosUV, CornersIDX, IndexV);

            std::pair<int, int> EdgeP0 = GetCornerSide(VertPosUV, CornersIDX, IndexS);
            std::pair<int, int> EdgeP1 = GetCornerSideVert(VertPosUV, CornersIDX, IndexV);

            SegmentsGroups.resize(SegmentsGroups.size() + 1);
            SegmentsSide.resize(SegmentsSide.size() + 1);
            ScalarType CurrR = StepSize;
            int step = 0;
            if (SType == STStochastic)
            {
                do
                {
                    StochasticSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, EdgeP0, EdgeP1,
                                                                  CurrR, BorderSeg, SegIndex2D,
                                                                  SegmentsGroups.back());
                    // DeriveSegments(VertPosUV, Samples, S0, S1, CurrR, BorderSeg, SegIndex2D, SegmentsGroups.back());
                    CurrR /= 2;
                    step++;
                } while ((SegmentsGroups.back().size() < MINSAMPLE_SEGS) && (step < MAX_ATTEMPT));
             }
            // if (SType == STBoundAlign)
            // {
            //     BAlignRulingSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, CornersIDX,
            //                                                     EdgeP0, EdgeP1, CurrR, SegmentsGroups.back());
            // }
            if (SType == STBBorderDist)
            {
                BDistanceRulingSampler<ScalarType>::DeriveSegments(VertPosUV, Faces, CornersIDX,
                                                                   EdgeP0, EdgeP1, CurrR, SegmentsGroups.back());
            }
            SegmentsSide.back().push_back(S0);
            SegmentsSide.back().push_back(S1);
        }
    }

    static bool EsteemLenght(const Geo::Segment2<ScalarType> &TestSeg,
                             const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                             const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                             const std::vector<std::vector<int>> &Faces,
                             const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                             ScalarType &LenghtCurv, ScalarType &LenghtStraight,
                             std::vector<Geo::Point3<ScalarType>> &SampledPos3D,
                             int NumSample = LENGHT_SAMPLE,
                             bool printDBG = false)
    {

        // std::vector<Geo::Point2<ScalarType> >  SampledPos2D;

        // scale a bit less to be sure to stay inside
        Geo::Segment2<ScalarType> ScaledSeg = TestSeg;
        Scale(ScaledSeg, 0.99999);
        Geo::Point3<ScalarType> SampledPos;
        ScalarType StepSize = Lenght(ScaledSeg) / NumSample;
        //        if (printDBG)
        //            std::cout<<"Ssize:"<<StepSize<<std::endl;
        Geo::Point2<ScalarType> SampleOrig = ScaledSeg.P(0);
        Geo::Point2<ScalarType> SampleDir = (ScaledSeg.P(1) - ScaledSeg.P(0));
        SampleDir.Normalize();
        for (int i = 0; i < NumSample; i++)
        {
            ScalarType DistSample = ((ScalarType)i * StepSize);
            Geo::Point2<ScalarType> SamplePos = SampleOrig + SampleDir * DistSample;

            int FacesIn;
            Geo::Point3<ScalarType> BaryCoords;
            bool IsInside = Index2D.FirstTrianglesOverPoint(VertPosUV, Faces, SamplePos, FacesIn, BaryCoords);

            if (IsInside)
            {
                Geo::Point3<ScalarType> Pos3D = InterpolatePosTriMesh(VertPos3D, Faces, FacesIn, BaryCoords);
                SampledPos3D.push_back(Pos3D);
            }
        }
        if (SampledPos3D.size() < 2)
            return false;

        LenghtCurv = 0;
        LenghtStraight = 0;
        for (int i = 0; i < SampledPos3D.size() - 1; i++)
        {
            Geo::Point3<ScalarType> P0 = SampledPos3D[i];
            Geo::Point3<ScalarType> P1 = SampledPos3D[i + 1];
            LenghtCurv += (P0 - P1).Norm();
        }
        LenghtStraight = (SampledPos3D[0] - SampledPos3D.back()).Norm();
        return true;
    }

    static Geo::Point2<ScalarType> Get2DFlatDir(const std::vector<Field::CrossF<ScalarType>> &FaceCurvUV,
                                                const int FacesIdx)
    {
        assert(FacesIdx >= 0);
        assert(FacesIdx < FaceCurvUV.size());
        Geo::Point3<ScalarType> DirFlat3D = FaceCurvUV[FacesIdx].GetSmallestKDir();
        Geo::Point2<ScalarType> DirFlat(DirFlat3D.X, DirFlat3D.Y);
        DirFlat.Normalize();
        return DirFlat;
    }

    static void Get2DBendDir(const std::vector<Field::CrossF<ScalarType>> &FaceCurvUV,
                             const int FacesIdx,
                             Geo::Point2<ScalarType> &DirBend,
                             ScalarType &BendVal)
    {
        assert(FacesIdx >= 0);
        assert(FacesIdx < FaceCurvUV.size());
        Geo::Point3<ScalarType> DirBend3D = FaceCurvUV[FacesIdx].GetBiggestKDir();
        DirBend = Geo::Point2<ScalarType>(DirBend3D.X, DirBend3D.Y);
        DirBend.Normalize();
        BendVal = std::max(fabs(FaceCurvUV[FacesIdx].K[0]), fabs(FaceCurvUV[FacesIdx].K[1]));
    }

    static ScalarType GetPriorityField(const std::vector<Field::CrossF<ScalarType>> &FaceCurvUV,
                                       const Geo::Point2<ScalarType> &DirSample,
                                       const int FacesIdx)
    {
        Geo::Point2<ScalarType> DirBend;
        ScalarType BendVal = 0;
        Get2DBendDir(FaceCurvUV, FacesIdx, DirBend, BendVal);
        ScalarType MisAlignVal = 1 - fabs(Geo::Dot(DirBend, DirSample));
        MisAlignVal *= BendVal;
        return (MisAlignVal);
    }

    static bool EsteemFieldAlign(const Geo::Segment2<ScalarType> &TestSeg,
                                 const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                 const std::vector<std::vector<int>> &Faces,
                                 const Geo::TriangleSpatialIndex2D<ScalarType> &Index2D,
                                 const std::vector<Field::CrossF<ScalarType>> &FaceCurvUV,
                                 ScalarType &Align,
                                 int NumSample = LENGHT_SAMPLE,
                                 bool printDBG = false)
    {

        std::vector<Geo::Point2<ScalarType>> SampledPos2D;

        // scale a bit less to be sure to stay inside
        Geo::Segment2<ScalarType> ScaledSeg = TestSeg;
        Scale(ScaledSeg, 0.99999);
        Geo::Point3<ScalarType> SampledPos;
        ScalarType StepSize = Lenght(ScaledSeg) / NumSample;
        //        if (printDBG)
        //            std::cout<<"Ssize:"<<StepSize<<std::endl;
        Geo::Point2<ScalarType> SampleOrig = ScaledSeg.P(0);
        Geo::Point2<ScalarType> SampleDir = (ScaledSeg.P(1) - ScaledSeg.P(0));
        SampleDir.Normalize();
        Align = 0;
        for (int i = 0; i < NumSample; i++)
        {
            ScalarType DistSample = ((ScalarType)i * StepSize);
            Geo::Point2<ScalarType> SamplePos = SampleOrig + SampleDir * DistSample;

            int FacesIn;
            Geo::Point3<ScalarType> BaryCoords;
            bool IsInside = Index2D.FirstTrianglesOverPoint(VertPosUV, Faces, SamplePos, FacesIn, BaryCoords);

            if (IsInside)
            {
                ScalarType CurrAlign = GetPriorityField(FaceCurvUV, SampleDir, FacesIn);
                Align += CurrAlign;
            }
        }
        return true;
    }

    static ScalarType FieldAlignPriority(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                         const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                         const std::vector<std::vector<int>> &Faces,
                                         const std::vector<Field::CrossF<ScalarType>> &FaceCurvUV,
                                         const std::vector<Geo::Segment2<ScalarType>> &SegmentsGroup,
                                         bool printDBG = false)
    {
        ScalarType CurrGroupPrio = 0;
        int num = 0;
        for (size_t j = 0; j < SegmentsGroup.size(); j++)
        {
            ScalarType AlignField = 0;
            Geo::Segment2<ScalarType> CandidateSegUV = SegmentsGroup[j];
            bool sampled = EsteemFieldAlign(CandidateSegUV, VertPosUV, Faces,
                                            TriIndex2D, FaceCurvUV, AlignField,
                                            LENGHT_SAMPLE, printDBG);

            //            if (printDBG)
            //            {
            //                std::cout<<"L Strg:"<<LenghtStraight<<std::endl;
            //                std::cout<<"L Curv:"<<LenghtCurv<<std::endl;
            //            }
            if (!sampled)
                continue;
            CurrGroupPrio += AlignField;
            num++;
        }
        std::cout << "Field Prio:" << CurrGroupPrio << std::endl;
        if (num == 0)
            CurrGroupPrio = 100000;
        else
            CurrGroupPrio /= num;
        // priority is inverse of the difference
        return (CurrGroupPrio);
        // return (1/CurrGroupDiff);
    }

    enum PriorityType
    {
        PT_Lenght,
        PT_Field
    };

    static ScalarType LengthDifferencePriority(const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                                               const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                               const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
                                               const std::vector<std::vector<int>> &Faces,
                                               const std::vector<Geo::Segment2<ScalarType>> &SegmentsGroup,
                                               bool printDBG = false)
    {
        ScalarType CurrGroupDiff = 0;
        int num = 0;
        for (size_t j = 0; j < SegmentsGroup.size(); j++)
        {
            ScalarType LenghtCurv, LenghtStraight;
            Geo::Segment2<ScalarType> CandidateSegUV = SegmentsGroup[j];
            std::vector<Geo::Point3<ScalarType>> SampledPos3D;
            bool sampled = EsteemLenght(CandidateSegUV, VertPos3D, VertPosUV, Faces,
                                        TriIndex2D, LenghtCurv, LenghtStraight,
                                        SampledPos3D, LENGHT_SAMPLE, printDBG);
            //            if (printDBG)
            //            {
            //                std::cout<<"L Strg:"<<LenghtStraight<<std::endl;
            //                std::cout<<"L Curv:"<<LenghtCurv<<std::endl;
            //            }
            if (!sampled)
                continue;
            num++;

            LenghtCurv = std::max(LenghtCurv, LenghtStraight);
            CurrGroupDiff += (LenghtCurv - LenghtStraight)/LenghtStraight; //(LenghtCurv-LenghtStraight)/LenghtStraight;
        }
        if (num == 0)
            CurrGroupDiff = 100000;
        else
            CurrGroupDiff /= num;
        // priority is inverse of the difference
        return (-CurrGroupDiff);
        // return (1/CurrGroupDiff);
    }

    //    static ScalarType CurvaturePriority(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
    //                                        const std::vector<Geo::Point2<ScalarType> > &VertPosUV,
    //                                        const Geo::TriangleSpatialIndex2D<ScalarType> &TriIndex2D,
    //                                        const std::vector<std::vector<int> > &Faces,
    //                                        const std::vector<Geo::Segment2<ScalarType> > &SegmentsGroup,
    //                                        bool printDBG=false)
    //    {
    //        //            ScalarType CurrGroupDiff=0;
    //        //            int num=0;
    //        //            for (size_t j=0;j<SegmentsGroup.size();j++)
    //        //            {
    //        //                ScalarType LenghtCurv,LenghtStraight;
    //        //                Geo::Segment2<ScalarType> CandidateSegUV=SegmentsGroup[j];
    //        //                std::vector<Geo::Point3<ScalarType> > SampledPos3D;
    //        //                bool sampled=EsteemLenght(CandidateSegUV,VertPos3D,VertPosUV,Faces,
    //        //                                          TriIndex2D,LenghtCurv,LenghtStraight,
    //        //                                          SampledPos3D,10,printDBG);
    //        //                //            if (printDBG)
    //        //                //            {
    //        //                //                std::cout<<"L Strg:"<<LenghtStraight<<std::endl;
    //        //                //                std::cout<<"L Curv:"<<LenghtCurv<<std::endl;
    //        //                //            }
    //        //                if(!sampled)continue;
    //        //                num++;

    //        //                LenghtCurv=std::max(LenghtCurv,LenghtStraight);
    //        //                CurrGroupDiff+=(LenghtCurv-LenghtStraight)/LenghtStraight;
    //        //            }

    //        //            //priority is inverse of the difference
    //        //            return (-CurrGroupDiff);
    //    }

    static void SampleSegByInterpolate(const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                                       const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                       const std::vector<std::vector<int>> &Faces,
                                       const std::vector<Field::CrossF<ScalarType>> &CrossUV,
                                       const std::vector<int> &CornersIDX,
                                       const ScalarType StepSize,
                                       // PriorityType PType,
                                       std::vector<Geo::Segment2<ScalarType>> &SelectedSeg,
                                       SampleType SType,
                                       bool printDBG = false)
    {
        SelectedSeg.clear();

        // initialize the grid
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV, Faces);

        std::vector<std::vector<Geo::Segment2<ScalarType>>> SegmentsSide;
        std::vector<std::vector<Geo::Segment2<ScalarType>>> SegmentsGroups;

        if (CornersIDX.size() <= 1)
        {
            // std::cout<<"A 0"<<std::endl;
            SampleSegGroupsNoCorners(VertPosUV, Faces, StepSize, TriIndex2D, SegmentsGroups);
            // std::cout<<"A 1"<<std::endl;
        }
        if ((CornersIDX.size() == 2))
        {
            // std::cout<<"B"<<std::endl;
            SampleSegGroupsTwoCorners(VertPosUV, Faces, CornersIDX, StepSize, TriIndex2D, SegmentsSide, SegmentsGroups);
        }
        if (CornersIDX.size() > 2)
        {
            // std::cout<<"C"<<std::endl;
            SampleSegGroups(VertPosUV, Faces, CornersIDX, StepSize, SegmentsSide, SegmentsGroups,SType);
        }

        // then check the priority for each group
        int chosenGroup = -1;
        ScalarType BestPrio = -std::numeric_limits<ScalarType>::max();
        // std::cout<<"Test"<<BestPrio<<std::endl;
        for (size_t i = 0; i < SegmentsGroups.size(); i++)
        {
            if (SegmentsGroups[i].size() == 0)
                continue;
            ScalarType CurrPrio = LengthDifferencePriority(VertPos3D, VertPosUV, TriIndex2D, Faces, SegmentsGroups[i], printDBG);
            //ScalarType CurrPrio=FieldAlignPriority(VertPosUV,TriIndex2D,Faces,CrossUV,SegmentsGroups[i],printDBG);
            //             if (printDBG)
            //             {std::cout<<"Group:"<<i<<" priority "<<CurrPrio<<std::endl;}
            if (CurrPrio > BestPrio)
            {
                BestPrio = CurrPrio;
                chosenGroup = i;
            }
        }
        //        if (chosenGroup==-1)
        //            chosenGroup=0;

        // assert(chosenGroup >= 0);
        // assert(chosenGroup < SegmentsGroups.size());
        // (on very small patches the Border sampler can find no ruling at all:
        // chosenGroup stayed -1 and in release SegmentsGroups[-1] crashed with
        // bad_alloc; try the stochastic sampler, otherwise no rulings)
        if (chosenGroup < 0)
        {
            if (SType != STStochastic)
            {
                SampleSegByInterpolate(VertPos3D, VertPosUV, Faces, CrossUV, CornersIDX,
                                       StepSize, SelectedSeg, STStochastic, printDBG);
                return;
            }
            std::cout << "WARNING: no ruling found on a patch of " << Faces.size()
                      << " faces" << std::endl;
            SelectedSeg.clear();
            return;
        }
        assert(chosenGroup < SegmentsGroups.size());
        SelectedSeg = SegmentsGroups[chosenGroup];
    }
    // END LAST VERSION

    static void SampleSegFrom(const Geo::Point2<ScalarType> &Ori,
                              const Geo::Point2<ScalarType> &Dir,
                              const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                              const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                              Geo::Segment2<ScalarType> &sampled_seg)
    {
        Geo::Point2<ScalarType> EndP0, EndP1;
        int SegIdx;
        bool found0 = SegIndex2D.FirstInteresect(BorderSeg, Ori, Dir, SegIdx, EndP0);
        bool found1 = SegIndex2D.FirstInteresect(BorderSeg, Ori, -Dir, SegIdx, EndP1);
        assert(found0);
        assert(found1);
        sampled_seg.P(0) = EndP0;
        sampled_seg.P(1) = EndP1;
    }

    // VERSION WITH GLOBAL SOLVE
#ifdef USE_GUROBI
    static void SampleSegByGlobalSolve(const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                                       const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                       const std::vector<std::vector<int>> &Faces,
                                       const std::vector<Field::CrossF<ScalarType>> &CrossUV,
                                       const std::vector<int> &CornersIDX,
                                       const ScalarType StepSize,
                                       // PriorityType PType,
                                       std::vector<Geo::Segment2<ScalarType>> &SelectedSeg,
                                       bool printDBG = false)
    {
        SelectedSeg.clear();

        // Initialize the border search structure
        std::vector<Geo::Segment2<ScalarType>> BorderSeg;
        Geo::SegmentSpatialIndex2D<ScalarType> BorderIndex2D;
        InitBorderSearch(VertPosUV, Faces, BorderSeg, BorderIndex2D);
        Geo::TriangleSpatialIndex2D<ScalarType> TriIndex2D;
        TriIndex2D.Init(VertPosUV, Faces);

        // sample points
        std::vector<Geo::Point2<ScalarType>> Orig;
        SampleSegmentGenPos(VertPosUV, Faces, StepSize * 8, Orig);

        // retrieve the field
        std::vector<Field::CrossF<ScalarType>> SampledCrossUV;
        for (size_t i = 0; i < Orig.size(); i++)
        {
            int FacesIn;
            Geo::Point3<ScalarType> BaryCoords;
            TriIndex2D.FirstTrianglesOverPoint(VertPosUV, Faces, Orig[i], FacesIn, BaryCoords);
            SampledCrossUV.push_back(CrossUV[FacesIn]);
        }
        // ATTERNTION SHOULD BE THE SAME SIZE cause sampling all faces
        assert(Orig.size() == Faces.size());
        assert(Orig.size() == CrossUV.size());
        std::vector<Geo::Segment2<ScalarType>> CandidateSegs;
        std::vector<ScalarType> CandidateSegPrio;
        Geo::Box2<ScalarType> BBUV;
        BBUV.Init(VertPosUV);
        ScalarType MaxD = BBUV.Diag();
        for (size_t i = 0; i < Orig.size(); i++)
        {
            // Sample Segments
            Geo::Point3<ScalarType> Dir03D = SampledCrossUV[i].GetDirection(0);
            Geo::Point3<ScalarType> Dir13D = SampledCrossUV[i].GetDirection(1);
            Geo::Point2<ScalarType> Dir0(Dir03D.X, Dir03D.Y);
            Geo::Point2<ScalarType> Dir1(Dir13D.X, Dir13D.Y);

            Dir0 = Dir0 * MaxD;
            Dir1 = Dir1 * MaxD;
            Geo::Segment2<ScalarType> sampled_seg0;
            SampleSegFrom(Orig[i], Dir0, BorderSeg, BorderIndex2D, sampled_seg0);

            Geo::Segment2<ScalarType> sampled_seg1;
            SampleSegFrom(Orig[i], Dir1, BorderSeg, BorderIndex2D, sampled_seg1);

            // compute priorities
            ScalarType LenghtCurv0, LenghtStraight0;
            std::vector<Geo::Point3<ScalarType>> SampledPos3D0;
            bool sampled0 = EsteemLenght(sampled_seg0, VertPos3D, VertPosUV, Faces,
                                         TriIndex2D, LenghtCurv0, LenghtStraight0,
                                         SampledPos3D0, 10, printDBG);

            ScalarType LenghtCurv1, LenghtStraight1;
            std::vector<Geo::Point3<ScalarType>> SampledPos3D1;
            bool sampled1 = EsteemLenght(sampled_seg1, VertPos3D, VertPosUV, Faces,
                                         TriIndex2D, LenghtCurv1, LenghtStraight1,
                                         SampledPos3D1, 10, printDBG);

            if (sampled0)
            {
                ScalarType LenghtCurv0 = std::max(LenghtCurv0, LenghtStraight0);
                ScalarType Prio0 = (LenghtCurv0 - LenghtStraight0) / LenghtStraight0;
                CandidateSegs.push_back(sampled_seg0);
                CandidateSegPrio.push_back(1 / (1 + Prio0));
            }

            if (sampled1)
            {
                ScalarType LenghtCurv1 = std::max(LenghtCurv1, LenghtStraight1);
                ScalarType Prio1 = (LenghtCurv1 - LenghtStraight1) / LenghtStraight1;
                CandidateSegs.push_back(sampled_seg1);
                CandidateSegPrio.push_back(1 / (1 + Prio1));
            }
        }

        // then check the collision
        std::vector<std::vector<int>> Collide(CandidateSegs.size());

        // initialize another grid
        //         Geo::SegmentSpatialIndex2D<ScalarType> CandIndex2D;
        //         CandIndex2D.Init(CandidateSegs);
        for (int i = 0; i < (int)CandidateSegs.size(); i++)
        {

            Geo::Box2<ScalarType> BBUV = Geo::SegmentBBox(CandidateSegs[i]);
            BBUV.Inflate(StepSize);

            //            std::cout<<"0"<<std::endl;
            //            std::vector<int> IntSegIdx;
            //            CandIndex2D.SegmentsInBox(CandidateSegs,BBUV,IntSegIdx);
            //            std::cout<<"1"<<std::endl;
            //            for (size_t j=0;j<IntSegIdx.size();j++)
            //            {
            for (size_t j = 0; j < CandidateSegs.size(); j++)
            {
                if (i == j)
                    continue;
                int IndexTestSeg = j; // IntSegIdx[j];
                if (IndexTestSeg == i)
                    continue; // no intersection with itself
                Geo::Segment2<ScalarType> TestSeg = CandidateSegs[IndexTestSeg];
                // if (IntersectSeg(CandidateSegs[i],TestSeg))
                ScalarType lambda;
                if (Geo::Intersect(TestSeg, CandidateSegs[i], lambda))
                {
                    Collide[i].push_back(IndexTestSeg);
                    continue;
                }
                ScalarType CurrD = MaxSegDist(CandidateSegs[i], TestSeg);
                if (CurrD < StepSize)
                {
                    Collide[i].push_back(IndexTestSeg);
                    continue;
                }
            }
        }

        try
        {
            // Create Gurobi environment
            GRBEnv env = GRBEnv();
            env.set("OutputFlag", "0"); // Set to 1 for detailed Gurobi output

            // Create Gurobi model
            GRBModel model = GRBModel(env);

            // Create decision variables
            std::vector<GRBVar> selected(CandidateSegs.size());
            for (int i = 0; i < CandidateSegs.size(); ++i)
            {
                selected[i] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY);
            }

            // // Constraint: Ensure at least three segments are selected
            // GRBLinExpr selectedSum = 0;
            // for (int i = 0; i < segments.size(); ++i) {
            //     selectedSum += selected[i];
            // }
            // model.addConstr(selectedSum >= 3);

            // Objective: Maximize the total priority of selected segments
            GRBLinExpr objExpr = 0.0;
            for (int i = 0; i < CandidateSegs.size(); ++i)
            {
                objExpr += CandidateSegPrio[i] * selected[i];
            }
            model.setObjective(objExpr, GRB_MAXIMIZE);

            // Constraint: If a segment is selected, none of its intersected segments should be selected
            for (int i = 0; i < Collide.size(); i++)
            {
                for (int j = 0; j < Collide[i].size(); j++)
                {
                    int IndexS0 = i;
                    int IndexS1 = Collide[i][j];
                    model.addConstr(selected[IndexS0] + selected[IndexS1] <= 1);
                }
            }

            // Optimize the model
            // Set an iteration limit of 1000 iterations
            // model.getEnv().set(GRB_IntParam_IterationLimit, 1000);

            model.optimize();

            // Check optimization status
            if (model.get(GRB_IntAttr_Status) == GRB_OPTIMAL)
            {
                std::cout << "Optimization successful!\n";
                std::cout << "Objective Value: " << model.get(GRB_DoubleAttr_ObjVal) << "\n";

                // Print selected segments
                std::cout << "Selected Segments: ";
                if (!CandidateSegs.empty())
                {
                    for (int i = 0; i < CandidateSegs.size(); ++i)
                    {
                        if (selected[i].get(GRB_DoubleAttr_X) > 0.5)
                        {
                            SelectedSeg.push_back(CandidateSegs[i]);
                            //                            selectedIndices.push_back(i);
                            //                            std::cout << i << " ";
                        }
                    }
                }
                else
                {
                    std::cout << "No segments to select.";
                }
                std::cout << "\n";
            }
            else
            {
                std::cerr << "Optimization failed. Status: " << model.get(GRB_IntAttr_Status) << "\n";
            }
        }
        catch (GRBException &e)
        {
            std::cerr << "Gurobi error: " << e.getMessage() << "\n";
        }
        catch (const std::exception &e)
        {
            std::cerr << "Standard exception: " << e.what() << "\n";
        }
    }
#endif

    static bool SaveCandidates(std::string Path,
                               const std::vector<Geo::Segment2<ScalarType>> &CandidateSegUV,
                               const std::vector<std::vector<Geo::Point3<ScalarType>>> &PolyLine3D,
                               const std::vector<ScalarType> &CandidateSegPriority,
                               const ScalarType StepSize)
    {
        std::ofstream fout(Path.c_str());
        if (!fout)
            return false;

        assert(CandidateSegUV.size() == PolyLine3D.size());
        assert(CandidateSegUV.size() == CandidateSegPriority.size());
        fout << "#s " << CandidateSegUV.size() << "\n";
        for (size_t i = 0; i < CandidateSegUV.size(); i++)
        {
            Geo::Point2<ScalarType> P0 = CandidateSegUV[i].P(0);
            Geo::Point2<ScalarType> P1 = CandidateSegUV[i].P(1);
            fout << "s " << i << "\n";
            fout << P0.X << " " << P0.Y << " " << P1.X << " " << P1.Y << "\n";
            fout << "prio " << CandidateSegPriority[i] << "\n";
            fout << "#p " << PolyLine3D[i].size() << "\n";
            for (size_t j = 0; j < PolyLine3D[i].size(); j++)
                fout << PolyLine3D[i][j].X << " " << PolyLine3D[i][j].Y << " " << PolyLine3D[i][j].Z << "\n";

            // then add conflicts
            std::vector<int> Collisions;
            Geo::Segment2<ScalarType> TestSeg0 = CandidateSegUV[i];
            for (size_t j = 0; j < CandidateSegUV.size(); j++)
            {
                // not check iwth itself
                if (i == j)
                    continue;
                Geo::Segment2<ScalarType> TestSeg1 = CandidateSegUV[j];
                bool collide = Collide(TestSeg0, TestSeg1, StepSize);
                if (collide)
                    Collisions.push_back(j);
            }
            fout << "#c " << Collisions.size() << "\n";
            for (size_t j = 0; j < Collisions.size(); j++)
                fout << Collisions[j] << " ";
            fout << "\n";
        }

        fout.close();
        return true;
    }

    struct BendingConstr
    {
        std::pair<int, int> E[3];
        ScalarType Lambda[3];
        ScalarType alpha;
        ScalarType Weight;

        BendingConstr()
        {
            E[0] = std::pair<int, int>(-1, -1);
            E[1] = std::pair<int, int>(-1, -1);
            E[2] = std::pair<int, int>(-1, -1);
            Lambda[0] = -1;
            Lambda[1] = -1;
            Lambda[2] = -1;
            alpha = -1;
            Weight = 1;
        }

        Geo::Point3<ScalarType> P(const std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                                  int IndexE, int IndexS)
        {
            assert(IndexE >= 0);
            assert(IndexE < 3);
            assert(IndexS >= 0);
            assert(IndexS < 2);
            int IndexV = -1;
            if (IndexS == 0)
                IndexV = E[IndexE].first;
            else
                IndexV = E[IndexE].second;
            assert(IndexV >= 0);
            assert(IndexV < VertPos3D.size());
            return (VertPos3D[IndexV]);
        }

        Geo::Point2<ScalarType> P(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                  int IndexE, int IndexS)
        {
            assert(IndexE >= 0);
            assert(IndexE < 3);
            assert(IndexS >= 0);
            assert(IndexS < 2);
            int IndexV = -1;
            if (IndexS == 0)
                IndexV = E[IndexE].first;
            else
                IndexV = E[IndexE].second;
            assert(IndexV >= 0);
            assert(IndexV < VertPosUV.size());
            return (VertPosUV[IndexV]);
        }

        Geo::Point2<ScalarType> InterpP(const std::vector<Geo::Point2<ScalarType>> &VertPosUV, int IndexE)
        {
            Geo::Point2<ScalarType> P0 = P(VertPosUV, IndexE, 0);
            Geo::Point2<ScalarType> P1 = P(VertPosUV, IndexE, 1);
            return (P0 * Lambda[IndexE] + P1 * (1 - Lambda[IndexE]));
        }

        void UpdateAlpha(const std::vector<Geo::Point2<ScalarType>> &VertPosUV)
        {
            Geo::Point2<ScalarType> P0 = InterpP(VertPosUV, 0);
            Geo::Point2<ScalarType> P1 = InterpP(VertPosUV, 1);
            Geo::Point2<ScalarType> P2 = InterpP(VertPosUV, 2);
            alpha = 1 - (P0 - P1).Norm() / (P2 - P0).Norm();
        }

        Geo::Point3<ScalarType> InterpP(const std::vector<Geo::Point3<ScalarType>> &VertPosUV, int IndexE)
        {
            Geo::Point3<ScalarType> P0 = P(VertPosUV, IndexE, 0);
            Geo::Point3<ScalarType> P1 = P(VertPosUV, IndexE, 1);
            return (P0 * Lambda[IndexE] + P1 * (1 - Lambda[IndexE]));
        }

        void Print()
        {
            std::cout << "E0:" << E[0].first << "," << E[0].second << std::endl;
            std::cout << "E1:" << E[1].first << "," << E[1].second << std::endl;
            std::cout << "E2:" << E[2].first << "," << E[2].second << std::endl;
        }
    };

    static void FindBendingConstraints(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                       const std::vector<std::vector<int>> &Faces,
                                       const std::vector<Geo::Segment2<ScalarType>> &SelectedSeg,
                                       const std::vector<std::pair<int, int>> &NewEdges,
                                       const ScalarType &AvgAni,
                                       // const ScalarType StepSize,
                                       std::vector<BendingConstr> &BendingPenalty,
                                       // optional: the patch before the refinement
                                       // with the per face anisotropy, to weight
                                       // each constraint with the anisotropy where
                                       // its central ruling passes
                                       const std::vector<Geo::Point2<ScalarType>> *AniUV = NULL,
                                       const std::vector<std::vector<int>> *AniFaces = NULL,
                                       const std::vector<ScalarType> *AniFaceQ = NULL)
    {
        ScalarType MaxAni = 0.4;
        const bool LocalAni = ((AniUV != NULL) && (AniFaces != NULL) && (AniFaceQ != NULL));
        Geo::TriangleSpatialIndex2D<ScalarType> AniIndex2D;
        if (LocalAni)
            AniIndex2D.Init(*AniUV, *AniFaces);
        BendingPenalty.clear();

        Geo::SegmentSpatialIndex2D<ScalarType> SegIndex2D;
        std::vector<Geo::Segment2<ScalarType>> ToTestSeg;

        // initialize the grid with borders and nex segs
        std::vector<std::pair<int, int>> BorderE;
        Geo::getBorderEdges(Faces, BorderE);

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

        for (size_t i = 0; i < BorderE.size(); i++)
        {
            int IndexV0 = BorderE[i].first;
            int IndexV1 = BorderE[i].second;
            assert(IndexV0 >= 0);
            assert(IndexV1 >= 0);
            assert(IndexV0 < VertPosUV.size());
            assert(IndexV1 < VertPosUV.size());

            Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
            ToTestSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
        }
        for (size_t i = 0; i < NewEdges.size(); i++)
        {
            int IndexV0 = NewEdges[i].first;
            int IndexV1 = NewEdges[i].second;
            assert(IndexV0 >= 0);
            assert(IndexV1 >= 0);
            assert(IndexV0 < VertPosUV.size());
            assert(IndexV1 < VertPosUV.size());

            Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
            ToTestSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
        }

        std::vector<std::pair<int, int>> ExtremeV = BorderE;
        ExtremeV.insert(ExtremeV.end(), NewEdges.begin(), NewEdges.end());
        SegIndex2D.Init(ToTestSeg);

        std::vector<Geo::Point2<ScalarType>> Ori;
        std::vector<Geo::Point2<ScalarType>> Dir0;
        std::vector<Geo::Point2<ScalarType>> Dir2;

        // then start sampling the segment
        int numInterval = 4;
        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);
        for (size_t i = 0; i < SelectedSeg.size(); i++)
        {
            Geo::Segment2<ScalarType> curr_s = SelectedSeg[i];
            //            int numInterval=floor(0.5+Geo::Lenght(curr_s)/StepSize);
            //            numInterval=std::max(numInterval,minInterval+1);
            ScalarType StepSize = Geo::Lenght(curr_s) / numInterval;

            Geo::Point2<ScalarType> StepDir = curr_s.P(1) - curr_s.P(0);
            StepDir.Normalize();
            Geo::Point2<ScalarType> OrigP = curr_s.P(0) + StepDir * StepSize / 2;

            for (int j = 0; j < numInterval; j++)
            {
                Geo::Point2<ScalarType> CurrP = OrigP;
                CurrP += StepDir * StepSize * j;

                // start from half step
                Ori.push_back(CurrP);

                Geo::Point2<ScalarType> OrthoDir = StepDir;
                OrthoDir.Normalize();
                OrthoDir = Geo::Orthogonal(OrthoDir);
                OrthoDir = OrthoDir * UVBox.Diag();
                Dir0.push_back(OrthoDir);
                Dir2.push_back(-OrthoDir);
            }
        }

        assert(Ori.size() == Dir0.size());
        assert(Ori.size() == Dir2.size());
        assert(Ori.size() >= numInterval);

        for (size_t i = 0; i < Ori.size(); i++)
        {

            // find the three points
            BendingConstr BConstr;

            // set the central V
            int closIDX;
            ScalarType lambda1;
            SegIndex2D.ClosestSeg(ToTestSeg, Ori[i], closIDX, BConstr.Lambda[1]);
            assert(closIDX >= 0);
            assert(closIDX < ExtremeV.size());
            BConstr.E[1] = ExtremeV[closIDX];

            // move a bit to not intersect the same
            Geo::Point2<ScalarType> Orig_mv0 = Ori[i] + Dir0[i] * 0.000001;
            Geo::Point2<ScalarType> Orig_mv1 = Ori[i] + Dir2[i] * 0.000001;

            int IntIdx0 = -1;
            bool found0 = SegIndex2D.FirstInteresect(ToTestSeg, Orig_mv0, Dir0[i], IntIdx0, BConstr.Lambda[0]);
            if (!found0)
                continue;
            assert(IntIdx0 >= 0);
            assert(IntIdx0 < ExtremeV.size());
            BConstr.E[0] = ExtremeV[IntIdx0];

            int IntIdx2 = -1;
            bool found2 = SegIndex2D.FirstInteresect(ToTestSeg, Orig_mv1, Dir2[i], IntIdx2, BConstr.Lambda[2]);
            if (!found2)
                continue;
            assert(IntIdx2 >= 0);
            assert(IntIdx2 < ExtremeV.size());
            BConstr.E[2] = ExtremeV[IntIdx2];
            BConstr.UpdateAlpha(VertPosUV);
            // BConstr.Weight = std::max((MaxAni - AvgAni), (ScalarType)0) / MaxAni;
            // (one weight for the whole patch, from the average anisotropy)
            ScalarType CurrAni = AvgAni;
            if (LocalAni)
            {
                int FaceIn = -1;
                Geo::Point3<ScalarType> Bary;
                bool found = AniIndex2D.FirstTrianglesOverPoint(*AniUV, *AniFaces, Ori[i], FaceIn, Bary);
                if (found && (FaceIn >= 0) && (FaceIn < (int)AniFaceQ->size()))
                    CurrAni = (*AniFaceQ)[FaceIn];
            }
            BConstr.Weight = std::max((MaxAni - CurrAni), (ScalarType)0) / MaxAni;
            BendingPenalty.push_back(BConstr);
        }
    }

    // adaptive bending weight from the anisotropy where each ruling passes
    // (false: one weight per patch from its average anisotropy, old behavior)
    static bool &LocalAdaptiveBend()
    {
        // static bool local_adaptive_bend = true;
        static bool local_adaptive_bend = false;
        return local_adaptive_bend;
    }

    static void RefinePatch(std::vector<Geo::Point3<ScalarType>> &VertPos3D,
                            std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                            std::vector<std::vector<int>> &Faces,
                            const std::vector<Field::CrossF<ScalarType>> &CrossUV,
                            const std::vector<int> &CornersIDX,
                            const ScalarType StepSize,
                            std::vector<std::pair<int, int>> &NewEdges,
                            std::vector<BendingConstr> &BendingConstr,
                            SampleType SType,
                            bool printDBG = false,
                            bool globalSolv = false) /*,
                               RefineMode RFMode=RFSide,
                               std::string SavePath=std::string())*/
    {
        // compute average anisotropy
        ScalarType AvgQ = 0;
        for (size_t i = 0; i < CrossUV.size(); i++)
        {
            AvgQ += CrossUV[i].Q;
        }
        AvgQ /= CrossUV.size();
        // std::cout<<"AVg Q:"<<AvgQ<<std::endl;
        // std::cout<<"After Filtering "<<FilteredSeg.size()<<" candidates"<<std::endl;
        std::vector<Geo::Segment2<ScalarType>> SelectedSeg;

        if (!globalSolv)
        {
            SampleSegByInterpolate(VertPos3D, VertPosUV, Faces, CrossUV,
                                   CornersIDX, StepSize, SelectedSeg, SType,printDBG);
        }
        else
        {
#ifdef USE_GUROBI
            SampleSegByGlobalSolve(VertPos3D, VertPosUV, Faces, CrossUV,
                                   CornersIDX, StepSize, SelectedSeg);
#else
            std::cout << "ERROR USE_GUROBI MUST BE DEFINED " << std::endl;
            exit(0);
#endif
        }

        std::vector<std::vector<Geo::Point2<ScalarType>>> PolyL;
        for (size_t i = 0; i < SelectedSeg.size(); i++)
        {
            Geo::Segment2<ScalarType> CurrS = SelectedSeg[i];
            Geo::Scale(CurrS, 1.001);
            PolyL.resize(PolyL.size() + 1);
            PolyL.back().push_back(CurrS.P(0));
            PolyL.back().push_back(CurrS.P(1));
        }

        // the patch before the refinement, with the anisotropy of each face
        // (CrossUV is per face), for the local adaptive bending weights
        std::vector<Geo::Point2<ScalarType>> AniUV;
        std::vector<std::vector<int>> AniFaces;
        std::vector<ScalarType> AniFaceQ;
        if (LocalAdaptiveBend() && (CrossUV.size() == Faces.size()))
        {
            AniUV = VertPosUV;
            AniFaces = Faces;
            for (size_t i = 0; i < CrossUV.size(); i++)
                AniFaceQ.push_back(CrossUV[i].Q);
        }

        RefineMesh<ScalarType>::SplitMeshWithUVPolylines(VertPos3D, VertPosUV,
                                                         Faces, PolyL,
                                                         NewEdges, 0, false);
        // then retrieve the edges

        // FindBendingConstraints(VertPosUV, Faces, SelectedSeg, NewEdges, AvgQ, BendingConstr);
        if (AniFaceQ.size() > 0)
            FindBendingConstraints(VertPosUV, Faces, SelectedSeg, NewEdges, AvgQ, BendingConstr,
                                   &AniUV, &AniFaces, &AniFaceQ);
        else
            FindBendingConstraints(VertPosUV, Faces, SelectedSeg, NewEdges, AvgQ, BendingConstr);
    }

    static void MakeConsistentAlongEdges(std::vector<Geo::Point3<ScalarType>> &VertPos,
                                         std::vector<std::vector<int>> &Faces)
    {

        // WriteOBJ("test0.obj",VertPos,Faces);
        // ScalarType delta = std::numeric_limits<ScalarType>::epsilon() * 2;
        // ClusterCloseVert(VertPos,Faces,delta);
        //  WriteOBJ("test0.obj",VertPos,Faces);
        bool inserted = false;
        do
        {
            std::vector<Geo::Point3<ScalarType>> VertPosMerged = VertPos;
            std::vector<std::vector<int>> FacesMerged = Faces;
            RemoveDuplicatedVert<ScalarType>(VertPosMerged, FacesMerged);

            inserted = false;
            std::vector<size_t> bordervIDX;
            Geo::getBorderVert(FacesMerged, bordervIDX);

            std::vector<std::pair<int, int>> BorderE;
            Geo::getBorderEdges(FacesMerged, BorderE);
            std::vector<Geo::Segment3<ScalarType>> BorderESeg;
            for (size_t i = 0; i < BorderE.size(); i++)
            {
                int IndexV0 = BorderE[i].first;
                int IndexV1 = BorderE[i].second;
                Geo::Point3<ScalarType> P0 = VertPosMerged[IndexV0];
                Geo::Point3<ScalarType> P1 = VertPosMerged[IndexV1];
                BorderESeg.push_back(Geo::Segment3<ScalarType>(P0, P1));
            }

            ScalarType DistThr = AvgEdgeLen(VertPos, Faces) * 0.0000001;

            std::map<Geo::Segment3<ScalarType>, Geo::Point3<ScalarType>> SplitSeg;

            // then find place to split
            // for (size_t i = 0; i < bordervIDX.size(); i++)
            // {
            //     assert(bordervIDX[i] >= 0);
            //     assert(bordervIDX[i] < VertPosMerged.size());
            //     Geo::Point3<ScalarType> CurrP = VertPosMerged[bordervIDX[i]];
            //     for (size_t j = 0; j < BorderESeg.size(); j++)
            //     {
            //         Geo::Segment3<ScalarType> curr_s = BorderESeg[j];
            //         curr_s.Sort();
            //         if (curr_s.P(0) == CurrP)
            //             continue;
            //         if ((curr_s.P(0)-CurrP).Norm()<DistThr)continue;
            //         if ((curr_s.P(1)-CurrP).Norm()<DistThr)continue;
            //         if (curr_s.P(1) == CurrP)
            //             continue;
            //         ScalarType currD = Geo::Distance(curr_s, CurrP);
            //         if (currD > DistThr)
            //             continue;
            //         SplitSeg[curr_s] = CurrP;
            //     }
            // }
            // the loop above is O(border vertices x border edges): border
            // vertices are now indexed in a grid and each segment only tests
            // the ones in its (inflated) bounding box.
            // BorderPos follows the bordervIDX order and PointsInBox returns
            // sorted indices, so keeping the last valid candidate gives the
            // same result as the original loop (where the last one wins)
            if (bordervIDX.size() > 0)
            {
                std::vector<Geo::Point3<ScalarType>> BorderPos;
                for (size_t i = 0; i < bordervIDX.size(); i++)
                {
                    assert(bordervIDX[i] >= 0);
                    assert(bordervIDX[i] < VertPosMerged.size());
                    BorderPos.push_back(VertPosMerged[bordervIDX[i]]);
                }
                Geo::PointSpatialIndex<ScalarType> BorderGrid;
                BorderGrid.Init(BorderPos);

                std::vector<int> Candidates;
                for (size_t j = 0; j < BorderESeg.size(); j++)
                {
                    Geo::Segment3<ScalarType> curr_s = BorderESeg[j];
                    curr_s.Sort();

                    Geo::Box3<ScalarType> SegBox;
                    SegBox.Set(curr_s.P(0));
                    SegBox.Add(curr_s.P(1));
                    SegBox.Inflate(DistThr);
                    BorderGrid.PointsInBox(BorderPos, SegBox, Candidates);

                    int LastValid = -1;
                    for (size_t k = 0; k < Candidates.size(); k++)
                    {
                        Geo::Point3<ScalarType> CurrP = BorderPos[Candidates[k]];
                        if (curr_s.P(0) == CurrP)
                            continue;
                        if ((curr_s.P(0) - CurrP).Norm() < DistThr)
                            continue;
                        if ((curr_s.P(1) - CurrP).Norm() < DistThr)
                            continue;
                        if (curr_s.P(1) == CurrP)
                            continue;
                        ScalarType currD = Geo::Distance(curr_s, CurrP);
                        if (currD > DistThr)
                            continue;
                        LastValid = Candidates[k];
                    }
                    if (LastValid >= 0)
                        SplitSeg[curr_s] = BorderPos[LastValid];
                }
            }

            // then do the split
            std::vector<std::vector<int>> NextF, NextE;
            Geo::getFFAdjacency(FacesMerged, NextF, NextE);
            std::vector<Geo::Point2<ScalarType>> PosUV(VertPos.size(),
                                                       Geo::Point2<ScalarType>(0, 0));
            int size0 = Faces.size();
            std::set<std::pair<Geo::Point3<ScalarType>, Geo::Point3<ScalarType>>> MarkedE;

            for (size_t i = 0; i < size0; i++)
            {
                bool do_split = false;

                bool to_split[3] = {false, false, false};
                Geo::Point3<ScalarType> Interp3D[3];
                Geo::Point2<ScalarType> InterpUV[3];

                for (size_t j = 0; j < 3; j++)
                {
                    // to_split[j]=false;
                    if (NextF[i][j] != -1)
                        continue;

                    int IndexV0 = Faces[i][j];
                    int IndexV1 = Faces[i][(j + 1) % 3];
                    Geo::Point3<ScalarType> P0 = VertPos[IndexV0];
                    Geo::Point3<ScalarType> P1 = VertPos[IndexV1];
                    Geo::Segment3<ScalarType> test_seg(P0, P1);
                    test_seg.Sort();

                    // to_split[j]=false;
                    InterpUV[j] = Geo::Point2<ScalarType>(0, 0);
                    if (SplitSeg.count(test_seg) == 0)
                        continue;
                    to_split[j] = true;

                    Interp3D[j] = SplitSeg[test_seg];
                    do_split = true;
                }
                if (!do_split)
                    continue;
                inserted = true;
                
                RefineMesh<ScalarType>::SplitTriangleFace(VertPos, PosUV, Faces,
                                                          i, to_split, Interp3D,
                                                          InterpUV, MarkedE,true);
            }
            //std::cout<<"SplitteD"<<std::endl;
            // RemoveDuplicatedVert<ScalarType>(VertPosMerged,FacesMerged);
        } while (inserted);
        // WriteOBJ("test1.obj",VertPos,Faces);
        // merge
    }
};
#endif
