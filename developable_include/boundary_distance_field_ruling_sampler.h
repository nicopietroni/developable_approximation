#ifndef BORDER_DISTANCE_RULING_SAMPLER
#define BORDER_DISTANCE_RULING_SAMPLER

#include <UV_param.h>
#include <point2.h>
#include <box2.h>
#include <mesh_functions.h>
#include <connectivity.h>
#include <segment2.h>
#include <polyline2.h>
#include <line2.h>
#include "general_functions_ruling_sampler.h"

#define MIN_STEPS 3

enum SampleType
{
    STStochastic,
    STBBorderDist
};

template <class ScalarType>
class BDistanceRulingSampler
{
    static bool GetBoundaryVertBetween(const std::vector<std::vector<int>> &Faces,
                                       const int IndexC0, const int IndexC1,
                                       std::vector<int> &VertSeq)
    {

        std::vector<std::vector<int>> BorderSeq;
        getBorderSequncesVert(Faces, BorderSeq);
        assert(BorderSeq.size() == 1);

        int IndexV0 = -1;
        for (size_t i = 0; i < BorderSeq[0].size(); i++)
            if (BorderSeq[0][i] == IndexC0)
            {
                IndexV0 = i;
                break;
            }

        if (IndexV0 == -1)
            return false;

        std::rotate(BorderSeq[0].begin(), BorderSeq[0].begin() + IndexV0, BorderSeq[0].end());

        bool found = false;
        for (size_t i = 0; i < BorderSeq[0].size(); i++)
        {
            VertSeq.push_back(BorderSeq[0][i]);
            if (BorderSeq[0][i] == IndexC1)
            {
                found = true;
                break;
            }
        }

        return found;
    }

    static void GetDistance(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                            const std::vector<int> &VertSeq,
                            const int IndexC0, const int IndexC1,
                            std::vector<ScalarType> &BorderDist)
    {
        Geo::Point2<ScalarType> Dir = VertPosUV[IndexC0] - VertPosUV[IndexC1];
        Dir.Normalize();
        Geo::Point2<ScalarType> Origin = VertPosUV[IndexC0];
        Geo::Line2<ScalarType> L(Origin, Dir);

        BorderDist.clear();
        for (size_t i = 0; i < VertSeq.size(); i++)
        {
            int IndexV = VertSeq[i];
            Geo::Point2<ScalarType> CurrP = VertPosUV[IndexV];
            ScalarType Dist = L.Distance(CurrP);
            BorderDist.push_back(Dist);
        }
    }

    static void GetDistancePolyL(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                 const std::vector<int> &VertSeq,
                                 std::vector<ScalarType> &BorderDist)
    {
        BorderDist.clear();
        BorderDist.push_back(0);
        ScalarType CurrL = 0;
        for (size_t i = 1; i < VertSeq.size(); i++)
        {
            int IndexV0 = VertSeq[i - 1];
            int IndexV1 = VertSeq[i];
            Geo::Point2<ScalarType> CurrP0 = VertPosUV[IndexV0];
            Geo::Point2<ScalarType> CurrP1 = VertPosUV[IndexV1];
            CurrL += (CurrP1 - CurrP0).Norm();
            BorderDist.push_back(CurrL);
        }
    }

    static void NormalizeDistances(std::vector<ScalarType> &DistSeq)
    {
        auto MaxEl = std::max_element(DistSeq.begin(), DistSeq.end());
        ScalarType maxElement = (*MaxEl);
        // degenerate (max zero): nothing to normalize, avoid the division by 0
        // (a negative max is fine: the division also flips the sign)
        if (maxElement == 0)
            return;
        for (size_t i = 0; i < DistSeq.size(); i++)
            DistSeq[i] /= maxElement;
    }

    static void CombineDistances(const std::vector<ScalarType> &DistSeq0,
                                 const std::vector<ScalarType> &DistSeq1,
                                 std::vector<ScalarType> &Combined)
    {
        assert(DistSeq0.size() > 1);
        assert(DistSeq0.size() == DistSeq1.size());
        ScalarType size_s = DistSeq0.size() - 1;
        for (size_t i = 0; i < DistSeq0.size(); i++)
        {
            // ScalarType Weight0 = (1 - DistSeq0[i]);
            // ScalarType Weight1 = (1 - DistSeq1[i]);
            // ScalarType Weight0N = Weight0 / (Weight0 + Weight1);
            // ScalarType Weight1N = Weight1 / (Weight0 + Weight1);
            ScalarType Weight0N = 1 - ((ScalarType)i) / size_s;
            ScalarType Weight1N = 1 - Weight0N;
            ScalarType Val0 = DistSeq0[i];
            ScalarType Val1 = 1 - DistSeq1[i];
            ScalarType Val = Val0 * Weight0N + Val1 * Weight1N;
            Combined.push_back(Val);
        }
    }

    static bool SampleAtValue(const std::vector<Geo::Point2<ScalarType>> &UVSeq,
                              const std::vector<ScalarType> &UValues,
                              const ScalarType &UValue,
                              std::vector<Geo::Point2<ScalarType>> &InterpPos)
    {
        assert(UVSeq.size() == UValues.size());
        bool found = false;
        // must iterate till the end to get the last one
        for (size_t i = 0; i < UValues.size() - 1; i++)
        {
            ScalarType UVal0 = UValues[i];
            ScalarType UVal1 = UValues[i + 1];
            if ((UValue >= UVal0) && (UValue <= UVal1))
            {
                ScalarType UValueDiff = UValue - UVal0;
                ScalarType Alpha = 1 - UValueDiff / (UVal1 - UVal0);
                Geo::Point2<ScalarType> CurrInterpPos = UVSeq[i] * Alpha + UVSeq[i + 1] * (1 - Alpha);
                InterpPos.push_back(CurrInterpPos);
                found = true;
                // return true;
            }
        }
        return found;
    }

    static void SampleByDistField(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                                  const std::vector<int> &VertSeq,
                                  const std::vector<ScalarType> &CombinedDist,
                                  const int IntervalNum,
                                  std::vector<std::vector<Geo::Point2<ScalarType>>> &SampledPos)
    {
        std::vector<Geo::Point2<ScalarType>> UVSeq;
        for (size_t i = 0; i < VertSeq.size(); i++)
            UVSeq.push_back(VertPosUV[VertSeq[i]]);

        auto MaxEl = std::max_element(CombinedDist.begin(),
                                      CombinedDist.end());

        // ScalarType StepVal = 0.999 * (*MaxEl) / IntervalNum;
        ScalarType StepVal = (*MaxEl) / IntervalNum;

        ScalarType Step0 = StepVal * 0.5;
        for (size_t i = 0; i < IntervalNum; i++)
        {
            ScalarType CurrVal = Step0 + StepVal * i;
            std::vector<Geo::Point2<ScalarType>> InterpPos;
            // all the crossings of the value: with a non monotone parameter
            // there are several, the ruling is then the farthest pair (tested:
            // taking a single ordered crossing, or forcing the parameter
            // monotone, gives better results on some models and worse on
            // others, so the original choice is kept)
            bool found = SampleAtValue(UVSeq, CombinedDist, CurrVal, InterpPos);
            // if (found)
            //     SampledPos.push_back(InterpPos);
            // else
            //     std::cout << "Value:" << CurrVal << std::endl;
            // one entry per value (empty if not found): the samples of the two
            // border chains are paired by value, skipping a value shifted them
            if (!found)
                std::cout << "Value:" << CurrVal << std::endl;
            SampledPos.push_back(InterpPos);
        }
    }

public:
    // the border parameters made monotone with the best L2 approximation
    // (isotonic regression, pool adjacent violators) instead of using the
    // raw ones, that cross the same value several times where the border
    // goes back and forth (false: raw parameters, old behavior)
    static bool &MonotoneParam()
    {
        // static bool monotone_param = true;
        // (tested on 16, metro, vase: identical results, the non monotone
        // parts are not where the rulings are sampled)
        static bool monotone_param = false;
        return monotone_param;
    }

    // the border parameter is only the arc length (no distance from the
    // opposite sides): tested better on 16 and metro, fewer patches but a
    // larger average error on the vase (false: old behavior)
    static bool &ArcLengthParam()
    {
        static bool arc_length_param = false;
        return arc_length_param;
    }

private:
    // isotonic regression (non decreasing), then strictly increasing by a tiny
    // step so that every value has a single crossing; extremes kept at 0 and 1
    static void MakeMonotoneL2(std::vector<ScalarType> &vec)
    {
        if (vec.size() < 3)
            return;
        // pool adjacent violators
        std::vector<ScalarType> BlockVal;
        std::vector<int> BlockSize;
        for (size_t i = 0; i < vec.size(); i++)
        {
            BlockVal.push_back(vec[i]);
            BlockSize.push_back(1);
            while ((BlockVal.size() > 1) &&
                   (BlockVal[BlockVal.size() - 2] > BlockVal.back()))
            {
                ScalarType V1 = BlockVal.back();
                int S1 = BlockSize.back();
                BlockVal.pop_back();
                BlockSize.pop_back();
                ScalarType V0 = BlockVal.back();
                int S0 = BlockSize.back();
                BlockVal.back() = (V0 * S0 + V1 * S1) / (S0 + S1);
                BlockSize.back() = S0 + S1;
            }
        }
        size_t k = 0;
        for (size_t b = 0; b < BlockVal.size(); b++)
            for (int j = 0; j < BlockSize[b]; j++)
                vec[k++] = BlockVal[b];
        ScalarType delta = 1e-6 / vec.size();
        for (size_t i = 1; i < vec.size(); i++)
            if (vec[i] <= vec[i - 1])
                vec[i] = vec[i - 1] + delta;
        NormalizeDistances(vec);
        vec[0] = 0;
        vec.back() = 1;
    }

    static void makeMonotone(std::vector<ScalarType> &vec,
                             bool increasing,
                             std::vector<int> &Changed,
                             ScalarType perc = 0.01)
    {
        Changed.clear();
        ScalarType delta = perc / vec.size();
        for (size_t i = 1; i < vec.size(); ++i)
        {
            if (increasing && (vec[i] < (vec[i - 1] + delta)))
            {
                vec[i] = vec[i - 1] + delta;
                Changed.push_back(i);
            }
            if ((!increasing) && (vec[i] > (vec[i - 1] - delta)))
            {
                vec[i] = vec[i - 1] - delta;
                Changed.push_back(i);
            }
        }
    }

    static void SmoothStep(std::vector<ScalarType> &DistVal,
                           const std::vector<int> &to_ChangeV)
    {
        std::set<int> to_ChangeVSet(to_ChangeV.begin(), to_ChangeV.end());

        if (DistVal.size() < 3)
            return;
        std::vector<ScalarType> NewVal(DistVal.size(), 0);
        for (size_t i = 1; i < DistVal.size() - 1; i++)
        {
            if (to_ChangeVSet.count(i) == 0)
            {
                NewVal[i] = DistVal[i];
            }
            else
            {
                NewVal[i] = DistVal[i - 1] + DistVal[i] + DistVal[i + 1];
                NewVal[i] /= 3;
            }
        }
        NewVal[0] = DistVal[0];
        NewVal.back() = DistVal.back();
        DistVal = NewVal;
    }

    static void Smooth(std::vector<ScalarType> &DistVal,
                       int step_num,
                       const std::vector<int> &to_ChangeV)
    {
        for (int s = 0; s < step_num; s++)
            SmoothStep(DistVal, to_ChangeV);
    }

    // static void minimizeGradientVariation(std::vector<ScalarType> &DistVal,
    //                                       int minGradient)
    // {
    //     int changes = 0;
    //     for (size_t i = 1; i < DistVal.size(); ++i)
    //     {
    //         // int gradient = std::abs(vec[i] - vec[i - 1]);
    //         // if (gradient < minGradient)
    //         // {
    //         //     changes++;
    //         //     // Adjust the current element to ensure the gradient is at least minGradient
    //         //     if (vec[i] > vec[i - 1])
    //         //     {
    //         //         vec[i] = vec[i - 1] + minGradient;
    //         //     }
    //         //     else
    //         //     {
    //         //         vec[i] = vec[i - 1] - minGradient;
    //         //     }
    //         // }
    //     }
    //     return changes;
    // }

    static void ProcessDistanceVect(std::vector<ScalarType> &DistVal,
                                    int smooth_steps,
                                    bool increasing)
    {
        // Smooth(DistVal, 100);
        std::vector<int> ChangedV;
        // makeMonotone(DistVal, increasing, ChangedV);
        NormalizeDistances(DistVal);
        // Smooth(DistVal, smooth_steps, ChangedV);
    }

    static void InterpDistanceVects(const std::vector<ScalarType> &DistVal0,
                                    const std::vector<ScalarType> &DistVal1,
                                    ScalarType Alpha,
                                    std::vector<ScalarType> &Interp)
    {
        for (size_t i = 0; i < DistVal0.size(); i++)
        {
            ScalarType InterpVal = DistVal0[i] * Alpha + DistVal1[i] * (1 - Alpha);
            Interp.push_back(InterpVal);
        }
    }

public:
    static bool DeriveSegments(const std::vector<Geo::Point2<ScalarType>> &VertPosUV,
                               const std::vector<std::vector<int>> &Faces,
                               const std::vector<int> &CornerIDX,
                               const std::pair<int, int> &SegCorn0,
                               const std::pair<int, int> &SegCorn1,
                               const ScalarType TargetStepSize,
                               std::vector<Geo::Segment2<ScalarType>> &SampledSeg)
    {
        // int smooth_steps = 10;

        if (CornerIDX.size() == 3)
        {
            Geo::Point2<ScalarType> Dir0 = VertPosUV[SegCorn0.first] - VertPosUV[SegCorn0.second];
            RulingFunctions<ScalarType>::SampleParallelAtDir(VertPosUV, Faces, TargetStepSize, Dir0, SampledSeg);
            return true;
        }
        // if (CornerIDX.size() < 3)
        //     return false;
        // if (SegCorn0.first == SegCorn0.second)
        //     return false;
        // if (SegCorn1.first == SegCorn1.second)
        //     return false;

        Geo::Point2<ScalarType> Dir0 = VertPosUV[SegCorn0.first] - VertPosUV[SegCorn0.second];
        Geo::Point2<ScalarType> Dir1 = VertPosUV[SegCorn1.second] - VertPosUV[SegCorn1.first];
        Dir0.Normalize();
        Dir1.Normalize();
        ScalarType Alpha = (1 + (Geo::Dot(Dir0, Dir1))) / 2;

        ScalarType Dist0 = (VertPosUV[SegCorn0.first] - VertPosUV[SegCorn1.second]).Norm();
        ScalarType Dist1 = (VertPosUV[SegCorn0.second] - VertPosUV[SegCorn1.first]).Norm();
        ScalarType AvgL = (Dist0 + Dist1) / 2;
        int StepNum = floor(0.5 + AvgL / TargetStepSize);
        StepNum = std::max(StepNum, MIN_STEPS);

        std::vector<int> VertSeq0;
        bool found0 = GetBoundaryVertBetween(Faces, SegCorn0.second, SegCorn1.first, VertSeq0);
        assert(found0);
        std::vector<int> VertSeq1;
        bool found1 = GetBoundaryVertBetween(Faces, SegCorn1.second, SegCorn0.first, VertSeq1);
        assert(found1);
        std::reverse(VertSeq1.begin(), VertSeq1.end());

        // compute distance first side
        std::vector<ScalarType> DistSeq0_0;
        GetDistance(VertPosUV, VertSeq0, SegCorn0.first, SegCorn0.second, DistSeq0_0);
        // ScalarType MaxD0=(*std::max_element(DistSeq0_0.begin(),DistSeq0_0.end()));
        NormalizeDistances(DistSeq0_0);
        // ProcessDistanceVect(DistSeq0_0, smooth_steps, true);

        std::vector<ScalarType> DistSeq0_1;
        GetDistance(VertPosUV, VertSeq0, SegCorn1.first, SegCorn1.second, DistSeq0_1);
        // ScalarType MaxD1=(*std::max_element(DistSeq0_1.begin(),DistSeq0_1.end()));
        NormalizeDistances(DistSeq0_1);
        // Smooth(DistSeq0_1, smooth_steps);
        // makeMonotone(DistSeq0_1, false);
        // ProcessDistanceVect(DistSeq0_1, smooth_steps, false);

        std::vector<ScalarType> CombinedDist0;
        CombineDistances(DistSeq0_0, DistSeq0_1, CombinedDist0);
        NormalizeDistances(CombinedDist0);

        // Smooth(CombinedDist0,smooth_steps);
        // makeMonotone(CombinedDist0, true);
        // ProcessDistanceVect(CombinedDist0, smooth_steps, true);
        CombinedDist0[0] = 0;
        CombinedDist0.back() = 1;

        // compute distance second side
        std::vector<ScalarType> DistSeq1_0;
        GetDistance(VertPosUV, VertSeq1, SegCorn0.first, SegCorn0.second, DistSeq1_0);
        NormalizeDistances(DistSeq1_0);
        // ProcessDistanceVect(DistSeq1_0, smooth_steps, true);

        std::vector<ScalarType> DistSeq1_1;
        GetDistance(VertPosUV, VertSeq1, SegCorn1.first, SegCorn1.second, DistSeq1_1);
        NormalizeDistances(DistSeq1_1);
        // ProcessDistanceVect(DistSeq1_1, smooth_steps, false);

        std::vector<ScalarType> CombinedDist1;
        CombineDistances(DistSeq1_0, DistSeq1_1, CombinedDist1);
        NormalizeDistances(CombinedDist1);
        // ProcessDistanceVect(CombinedDist1, smooth_steps, true);
        CombinedDist1[0] = 0;
        CombinedDist1.back() = 1;

        std::vector<ScalarType> BorderLDist0;
        GetDistancePolyL(VertPosUV, VertSeq0, BorderLDist0);
        NormalizeDistances(BorderLDist0);

        std::vector<ScalarType> BorderLDist1;
        GetDistancePolyL(VertPosUV, VertSeq1, BorderLDist1);
        NormalizeDistances(BorderLDist1);

        std::vector<ScalarType> FinalD0;
        InterpDistanceVects(CombinedDist0, BorderLDist0, Alpha, FinalD0);
        NormalizeDistances(FinalD0);
        FinalD0[0] = 0;
        FinalD0.back() = 1;

        std::vector<ScalarType> FinalD1;
        InterpDistanceVects(CombinedDist1, BorderLDist1, Alpha, FinalD1);
        NormalizeDistances(FinalD1);
        FinalD1[0] = 0;
        FinalD1.back() = 1;

        if (ArcLengthParam())
        {
            FinalD0 = BorderLDist0;
            FinalD1 = BorderLDist1;
        }
        if (MonotoneParam())
        {
            MakeMonotoneL2(FinalD0);
            MakeMonotoneL2(FinalD1);
        }

        // int StepNum=(MaxD0*0.5+MaxD1*0.5)/TargetStepSize;
        // StepNum=std::max(StepNum,MIN_STEPS);
        std::vector<std::vector<Geo::Point2<ScalarType>>> SampledPos0;
        SampleByDistField(VertPosUV, VertSeq0, FinalD0, StepNum, SampledPos0);

        std::vector<std::vector<Geo::Point2<ScalarType>>> SampledPos1;
        SampleByDistField(VertPosUV, VertSeq1, FinalD1, StepNum, SampledPos1);

        assert(SampledPos0.size() == SampledPos1.size());
        SampledSeg.clear();

        // for (size_t i = 0; i < SampledPos0.size(); i++)
        // {
        for (size_t i = 0; i < std::min(SampledPos0.size(), SampledPos1.size()); i++)
        {
            // value not found on one of the two chains
            if (SampledPos0[i].empty() || SampledPos1[i].empty())
                continue;
            Geo::Point2<ScalarType> P0, P1;
            ScalarType maxD = 0;
            for (size_t j = 0; j < SampledPos0[i].size(); j++)
                for (size_t k = 0; k < SampledPos1[i].size(); k++)
                {
                    Geo::Point2<ScalarType> TestP0 = SampledPos0[i][j];
                    Geo::Point2<ScalarType> TestP1 = SampledPos1[i][k];
                    ScalarType TestDist = (TestP0 - TestP1).Norm();
                    if (TestDist < maxD)
                        continue;
                    maxD = TestDist;
                    P0 = TestP0;
                    P1 = TestP1;
                }
            SampledSeg.push_back(Geo::Segment2<ScalarType>(P0, P1));
        }

        // sample outside boundaries
        Geo::Segment2<ScalarType> S0(VertPosUV[SegCorn0.first], VertPosUV[SegCorn0.second]);
        Geo::Segment2<ScalarType> S1(VertPosUV[SegCorn1.first], VertPosUV[SegCorn1.second]);

        std::vector<Geo::Segment2<ScalarType>> SideSeg0;
        RulingFunctions<ScalarType>::SampleParallelFromSeg(VertPosUV, Faces, TargetStepSize, S0, SideSeg0);

        std::vector<Geo::Segment2<ScalarType>> SideSeg1;
        RulingFunctions<ScalarType>::SampleParallelFromSeg(VertPosUV, Faces, TargetStepSize, S1, SideSeg1);

        // dont add the first one because already sampled
        SampledSeg.insert(SampledSeg.end(), SideSeg0.begin(), SideSeg0.end());
        SampledSeg.insert(SampledSeg.end(), SideSeg1.begin(), SideSeg1.end());

        RulingFunctions<ScalarType>::SplitSegBoundary(VertPosUV, Faces, SampledSeg);
        RulingFunctions<ScalarType>::RemoveAllIntersecting(SampledSeg);

        return true;
    }
};
#endif
