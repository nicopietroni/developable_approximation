#ifndef STOCHASTIC_RULING_SAMPLER
#define STOCHASTIC_RULING_SAMPLER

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
class StochasticSampler
{

    //    //LAST VERSION
    static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg0,
                                 const Geo::Segment2<ScalarType> &seg1)
    {
        ScalarType D0S0 = Geo::Distance(seg0.P(0), seg1);
        ScalarType D1S0 = Geo::Distance(seg0.P(1), seg1);
        ScalarType D0 = std::max(D0S0, D1S0);
        ScalarType D0S1 = Geo::Distance(seg1.P(0), seg0);
        ScalarType D1S1 = Geo::Distance(seg1.P(1), seg0);
        ScalarType D1 = std::max(D0S1, D1S1);
        return (std::min(D0, D1));
    }

    static ScalarType MaxSegDist(const Geo::Segment2<ScalarType> &seg_test,
                                 const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    {
        ScalarType minD = std::numeric_limits<ScalarType>::max();
        for (size_t i = 0; i < SegSet.size(); i++)
            minD = std::min(minD, MaxSegDist(seg_test, SegSet[i]));
        return minD;
    }

    static bool IntersectSeg(const Geo::Segment2<ScalarType> &seg_test,
                             const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    {
        ScalarType lambda = 0;
        for (size_t i = 0; i < SegSet.size(); i++)
            if (Geo::Intersect(seg_test, SegSet[i], lambda))
                return true;
        return false;
    }

    static ScalarType DistanceSeg(const Geo::Segment2<ScalarType> &Seg0,
                                  const std::vector<Geo::Segment2<ScalarType>> &SegSet)
    {
        ScalarType minD = std::numeric_limits<ScalarType>::max();
        for (size_t i = 0; i < SegSet.size(); i++)
        {
            Geo::Point2<ScalarType> p0, p1;
            ScalarType Dist = ClosestPoint(Seg0, SegSet[i], p0, p1);
            minD = std::min(minD, Dist);
        }
        return (minD);
    }

    static Geo::Point2<ScalarType> InterpolateDir(const Geo::Point2<ScalarType> &Dir0,
                                                  const Geo::Point2<ScalarType> &Dir1,
                                                  const ScalarType &delta)
    {
        Geo::Point2<ScalarType> Dir0N = Dir0;
        Geo::Point2<ScalarType> Dir1N = Dir1;
        Dir0N.Normalize();
        Dir1N.Normalize();
        assert(delta >= 0);
        assert(delta <= 1);

        // std::cout<<"Cross:"<<Geo::Cross(Dir0N,Dir1N)<<std::endl;
        // assert(Geo::Cross(Dir0N,Dir1N)>0);

        //        ScalarType Angle0=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);//Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir0N);
        //        ScalarType Angle1=Geo::PositiveAngleRad(Geo::Point2<ScalarType>(1,0),Dir1N);
        //        if (Geo::Cross(Dir0N,Dir1N)<0)
        //            std::swap(Dir0N,Dir1N);

        ScalarType AngleDiff = Geo::AngleRad(Dir0N, Dir1N);
        // ScalarType AngleDiff=-Geo::PositiveAngleRad(Dir0N,Dir1N);
        ScalarType AngleRot = AngleDiff * (1 - delta);
        //  ScalarType AngleDiff0=Geo::PositiveAngleRad(Dir0N,Dir1N);
        //        ScalarType AngleDiff1=Geo::PositiveAngleRad(Dir1N,Dir0N);
        // std::cout<<"Sum:"<<AngleDiff0+AngleDiff1<<std::endl;
        // ScalarType AngleInterp=Angle1+(delta*AngleDiff1);
        // Geo::Point2<ScalarType> Interp_dir=Geo::Point2<ScalarType>(cos(AngleInterp),sin(AngleInterp));
        // Geo::Point2<ScalarType> Interp_dir=Dir0N*delta+Dir1*(1-delta);
        Geo::Point2<ScalarType> Interp_dir;
        Interp_dir.X = Dir0N.X * std::cos(AngleRot) - Dir0N.Y * std::sin(AngleRot);
        Interp_dir.Y = Dir0N.X * std::sin(AngleRot) + Dir0N.Y * std::cos(AngleRot);
        return Interp_dir;
    }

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

    // incremental version of the greedy selection above (same result):
    // MaxSegDist against a set is the minimum over the set, so the per
    // candidate minimum is cached and updated only with the last selected
    // segment; for the same reason a candidate that is not discarded does
    // not intersect the already tested selected segments, so only the new
    // ones are tested. O(N*K) instead of O(N*K^2)
    static void AddGreedyByDist(const Geo::Segment2<ScalarType> &Seg0,
                                const Geo::Segment2<ScalarType> &Seg1,
                                const ScalarType &TargetD,
                                std::vector<Geo::Segment2<ScalarType>> &CandidateSeg)
    {
        std::vector<bool> Selected(CandidateSeg.size(), false);
        std::vector<bool> Discarded(CandidateSeg.size(), false);
        std::vector<Geo::Segment2<ScalarType>> TestSeg;
        std::vector<Geo::Segment2<ScalarType>> TestSeg0;
        TestSeg0.push_back(Seg0);
        TestSeg0.push_back(Seg1);

        // find the first one
        ScalarType maxDist0 = 0;
        int bestIdx0 = -1;
        for (int i = 0; i < (int)CandidateSeg.size(); i++)
        {
            ScalarType CurrD = MaxSegDist(CandidateSeg[i], TestSeg0);
            if (CurrD < maxDist0)
                continue;
            bestIdx0 = i;
            maxDist0 = CurrD;
        }
        assert(bestIdx0 >= 0);
        Selected[bestIdx0] = true;
        TestSeg.push_back(CandidateSeg[bestIdx0]);

        // cached distance of each candidate to the selected set
        std::vector<ScalarType> MinDistSel(CandidateSeg.size(),
                                           std::numeric_limits<ScalarType>::max());
        // number of selected segments already tested for intersection
        std::vector<size_t> IntersectTested(CandidateSeg.size(), 0);

        bool has_added = false;
        do
        {
            // update the cached distance with the last selected segment
            const Geo::Segment2<ScalarType> &LastSel = TestSeg.back();
            for (int i = 0; i < (int)CandidateSeg.size(); i++)
            {
                if (Selected[i] || Discarded[i])
                    continue;
                MinDistSel[i] = std::min(MinDistSel[i], MaxSegDist(CandidateSeg[i], LastSel));
            }

            // get the next to add
            ScalarType maxDist = 0;
            int bestIdx = -1;

            has_added = false;
            for (int i = 0; i < (int)CandidateSeg.size(); i++)
            {
                if (Selected[i])
                    continue;
                if (Discarded[i])
                    continue;
                ScalarType CurrD = MinDistSel[i];
                if (CurrD < TargetD)
                {
                    Discarded[i] = true;
                    continue;
                }
                if (CurrD < maxDist)
                    continue;

                // test only the selected segments not tested yet
                bool intersect = false;
                ScalarType lambda = 0;
                for (size_t j = IntersectTested[i]; j < TestSeg.size(); j++)
                    if (Geo::Intersect(CandidateSeg[i], TestSeg[j], lambda))
                    {
                        intersect = true;
                        break;
                    }
                if (intersect)
                {
                    Discarded[i] = true;
                    continue;
                }
                IntersectTested[i] = TestSeg.size();

                bestIdx = i;
                maxDist = CurrD;
            }

            if ((bestIdx != -1) && (maxDist > TargetD))
            {
                Selected[bestIdx] = true;
                TestSeg.push_back(CandidateSeg[bestIdx]);
                has_added = true;
            }

        } while (has_added);

        std::vector<Geo::Segment2<ScalarType>> Filtered_Seg;
        for (size_t i = 0; i < Selected.size(); i++)
        {
            if (!Selected[i])
                continue;
            Filtered_Seg.push_back(CandidateSeg[i]);
        }
        CandidateSeg = Filtered_Seg;
    }

    static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
                                                                  const Geo::Segment2<ScalarType> &Seg1,
                                                                  const ScalarType &delta)
    {
        assert(delta >= 0);
        assert(delta <= 1);
        Geo::Point2<ScalarType> Dir0 = Seg0.P(1) - Seg0.P(0);
        Geo::Point2<ScalarType> Dir1 = Seg1.P(0) - Seg1.P(1);
        Dir0.Normalize();
        Dir1.Normalize();

        ScalarType delta_interp = delta;
        if (Geo::Cross(Dir0, Dir1) < 0)
        {
            std::swap(Dir0, Dir1);
            delta_interp = 1 - delta_interp;
        }
        return InterpolateDir(Dir0, Dir1, delta_interp);
    }

    static Geo::Point2<ScalarType> InterpolateDirFromSideSegments(const Geo::Segment2<ScalarType> &Seg0,
                                                                  const Geo::Segment2<ScalarType> &Seg1,
                                                                  const Geo::Point2<ScalarType> &Pos)
    {
        ScalarType Dist0 = Geo::Distance(Seg0, Pos);
        ScalarType Dist1 = Geo::Distance(Seg1, Pos);

        ScalarType Cross0 = Geo::Cross((Seg0.P(1) - Seg0.P(0)), (Pos - Seg0.P(0)));
        ScalarType Cross1 = Geo::Cross((Seg1.P(1) - Seg1.P(0)), (Pos - Seg1.P(0)));

        ScalarType delta = 0.5;

        if ((Cross0 < 0) && (Cross1 > 0))
            delta = 0;

        if ((Cross0 > 0) && (Cross1 > 0))
            delta = 1 - Dist0 / (Dist0 + Dist1);

        if ((Cross0 > 0) && (Cross1 < 0))
            delta = 1;

        if ((Cross0 < 0) && (Cross1 < 0))
            delta = 1 - Dist0 / (Dist0 + Dist1);
        // assert(0);

        return (InterpolateDirFromSideSegments(Seg0, Seg1, delta));
    }

    static void SampleSegmentGenPos(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                    const std::vector<std::vector<int>> &Faces,
                                    // const ScalarType StepSize,
                                    std::vector<Geo::Point2<ScalarType>> &Samples)
    {
        Samples.clear();

        std::vector<Geo::Point2<ScalarType>> AllSamples;
        for (size_t i = 0; i < Faces.size(); i++)
        {
            int IndexV0 = Faces[i][0];
            int IndexV1 = Faces[i][1];
            int IndexV2 = Faces[i][2];
            Geo::Point2<ScalarType> P0 = VertPosUV[IndexV0];
            Geo::Point2<ScalarType> P1 = VertPosUV[IndexV1];
            Geo::Point2<ScalarType> P2 = VertPosUV[IndexV2];
            Geo::Point2<ScalarType> BaryP = (P0 + P1 + P2) / 3;
            AllSamples.push_back(BaryP);
        }
        Samples = AllSamples;
        // if (StepSize == 0)
        // {
        //     Samples = AllSamples;
        //     return;
        // }

        // ScalarType currRadius = StepSize;
        // std::vector<int> Selected;
        // do
        // {
        //     Selected.clear();
        //     Geo::MeshSampling<ScalarType>::SampleRadiusUV(AllSamples, currRadius, Selected);
        //     currRadius /= 2;
        // } while ((Selected.size() != AllSamples.size()) && (Selected.size() < MINSAMPLE_POINTS));

        // for (size_t i = 0; i < Selected.size(); i++)
        // {
        //     int IndexS = Selected[i];
        //     assert(IndexS >= 0);
        //     assert(IndexS < AllSamples.size());
        //     Samples.push_back(AllSamples[IndexS]);
        // }
    }

    static Geo::Segment2<ScalarType> GetSegmentFromCorners(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                                           const int &CornerIDX0, const int &CornerIDX1)
    {
        assert(CornerIDX0 >= 0);
        assert(CornerIDX0 < VertPosUV.size());

        assert(CornerIDX1 >= 0);
        assert(CornerIDX1 < VertPosUV.size());

        assert(CornerIDX0 != CornerIDX1);

        Geo::Point2<ScalarType> P0 = VertPosUV[CornerIDX0];
        Geo::Point2<ScalarType> P1 = VertPosUV[CornerIDX1];

        Geo::Segment2<ScalarType> SideSeg(P0, P1);
        return SideSeg;
    }

public:

    static void DeriveSegments(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                               const std::vector<std::vector<int>> &Faces,
                               const std::pair<int, int> &SegCorn0,
                               const std::pair<int, int> &SegCorn1,
                               const ScalarType StepSize,
                               const std::vector<Geo::Segment2<ScalarType>> &BorderSeg,
                               const Geo::SegmentSpatialIndex2D<ScalarType> &SegIndex2D,
                               std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        std::vector<Geo::Point2<ScalarType>> InitSamples;
        SampleSegmentGenPos(VertPosUV, Faces, InitSamples);

        // Get the current time point
        //        auto start_time = std::chrono::high_resolution_clock::now();
        Geo::Segment2<ScalarType> Seg0 = GetSegmentFromCorners(VertPosUV, SegCorn0.first, SegCorn0.second);
        Geo::Segment2<ScalarType> Seg1 = GetSegmentFromCorners(VertPosUV, SegCorn1.first, SegCorn1.second);

        SampledSeg.clear();

        Geo::Box2<ScalarType> UVBox;
        UVBox.Init(VertPosUV);

        for (size_t i = 0; i < InitSamples.size(); i++)
        {
            Geo::Point2<ScalarType> BaryP = InitSamples[i]; //(P0+P1+P2)/3;
            Geo::Point2<ScalarType> Dir = InterpolateDirFromSideSegments(Seg0, Seg1, BaryP);
            Dir.Normalize();
            Dir = Dir * UVBox.Diag();
            Geo::Point2<ScalarType> EndP0, EndP1;
            int SegIdx;
            bool found0 = SegIndex2D.FirstInteresect(BorderSeg, BaryP, Dir, SegIdx, EndP0);
            bool found1 = SegIndex2D.FirstInteresect(BorderSeg, BaryP, -Dir, SegIdx, EndP1);
            assert(found0);
            assert(found1);
            SampledSeg.push_back(Geo::Segment2<ScalarType>(EndP0, EndP1));
        }

        AddGreedyByDist(Seg0, Seg1, StepSize, SampledSeg);
    }
};
#endif
