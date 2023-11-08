#ifndef DEVELOPABLE_STATISTICS
#define DEVELOPABLE_STATISTICS

#include <UV_distortion.h>
#include <color_functions.h>
#include "developable_approximation.h"
//#include "laplacian_solve.h"
#include "mesh_functions.h"
#include <algorithm>
#include <numeric>

template <class ScalarType>
class DevelopableStatistics
{

    ScalarType MaxTHRJacDist;
    ScalarType MaxTHRAreaDist;
    ScalarType MaxTHREdgeDist;
    ScalarType MaxTHRAngleDist;
    ScalarType MaxTHRDistanceErr;
    //ScalarType MaxTHRLapErr;

    std::vector<ScalarType> UVFaceTargetDirtortion;
    std::vector<ScalarType> UVFaceSolvedDirtortion;
    std::vector<ScalarType> VertDistanceError;
    std::vector<Geo::Point3<ScalarType > > VertLaplacianError;
    std::vector<ScalarType > VertLaplacianErrorNorm;

    DevelopableApproximation<ScalarType> &DevApprox;

    ScalarType GetMaxUVDistortionVal(typename Geo::UVDistortion<ScalarType>::DistType DType)
    {

        switch(DType)
        {
        case Geo::UVDistortion<ScalarType>::AngleDist:
            return MaxTHRAngleDist;
            break;
        case Geo::UVDistortion<ScalarType>::EdgeDist:
            return MaxTHREdgeDist;
            break;
        case Geo::UVDistortion<ScalarType>::ScaledJacobianDist:
            return MaxTHRJacDist;
            break;
        case Geo::UVDistortion<ScalarType>::AreaDist:
            return MaxTHRAreaDist;
            break;
        default:
            assert(0);
        }
    }

public:

    void InitUVFaceTargetDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        Geo::UVDistortion<ScalarType>::ComputeDistortion(DevApprox.TargetVertPos,
                                                         DevApprox.TargetVertPosUV,
                                                         DevApprox.ConnectivityTris,
                                                         DType,
                                                         UVFaceTargetDirtortion);
    }

    void InitUVFaceSolvedDirtortion(typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        Geo::UVDistortion<ScalarType>::ComputeDistortion(DevApprox.SolvedVertPos,
                                                         DevApprox.SolvedVertPosUV,
                                                         DevApprox.ConnectivityTris,
                                                         DType,
                                                         UVFaceSolvedDirtortion);
    }

    void InitVertDistanceError()
    {
        VertDistanceError.resize(DevApprox.TargetVertPos.size());
        for (size_t i=0;i<VertDistanceError.size();i++)
            VertDistanceError[i]=(DevApprox.TargetVertPos[i]-DevApprox.SolvedVertPos[i]).Norm();
    }

//    void InitVertLaplacianError()
//    {
////        std::vector<std::vector<int> > Kernel;
////        std::vector< std::vector<Geo::Point3<ScalarType> > > LaplacianTarget;
////        std::vector<std::vector<ScalarType> > WeightTarget;

////        Geo::FindLaplaciaDataForMesh(DevApprox.TargetVertPos,DevApprox.Connectivity,
////                                     Kernel,LaplacianTarget,WeightTarget,
////                                     MT_Triangle,DevApprox.UseCotangentW);

////        std::vector< std::vector<Geo::Point3<ScalarType> > > LaplacianSolved;
////        std::vector<std::vector<ScalarType> > WeightSolved;
////        Geo::FindLaplaciaDataForMesh(DevApprox.SolvedVertPos,DevApprox.Connectivity,
////                                     Kernel,LaplacianSolved,WeightSolved,
////                                     MT_Triangle,DevApprox.UseCotangentW);

////        VertLaplacianError.resize(LaplacianTarget.size());
////        VertLaplacianErrorNorm.resize(LaplacianTarget.size());
////        for (size_t i=0;i<LaplacianTarget.size();i++)
////        {
////            Geo::Point3<ScalarType> TargetLap(0,0,0);
////            Geo::Point3<ScalarType> SolvedLap(0,0,0);
////            for (size_t j=0;j<LaplacianTarget[i].size();j++)
////            {
////                TargetLap+=LaplacianTarget[i][j]*WeightTarget[i][j];
////                SolvedLap+=LaplacianSolved[i][j]*WeightSolved[i][j];
////            }
////            VertLaplacianError[i]=TargetLap-SolvedLap;
////            VertLaplacianErrorNorm[i]=VertLaplacianError[i].Norm();
////        }
//    }

    void GetFaceTargetColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        ScalarType MaxV=GetMaxUVDistortionVal(DType);
        InitUVFaceTargetDirtortion(DType);
        Geo::GetColorByScalar<ScalarType>(UVFaceTargetDirtortion,MaxV,0,FaceColor);
    }

    void GetFaceSolvedColorByUVDistortion(std::vector<Geo::Point3<ScalarType> > &FaceColor,
                                          typename Geo::UVDistortion<ScalarType>::DistType DType)
    {
        ScalarType MaxV=GetMaxUVDistortionVal(DType);
        InitUVFaceSolvedDirtortion(DType);
        Geo::GetColorByScalar<ScalarType>(UVFaceSolvedDirtortion,MaxV,0,FaceColor);
    }

    void GetVertColorByDistance(std::vector<Geo::Point3<ScalarType> > &VertColor)
    {
        InitVertDistanceError();
        ScalarType MaxDistValue=MaxTHRDistanceErr*DevApprox.MeshBox.Diag();
        Geo::GetColorByScalar<ScalarType>(VertDistanceError,MaxDistValue,0,VertColor);
    }

//    void GetVertColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &VertColor)
//    {
//        ScalarType AvgLen=AvgEdgeLen(DevApprox.TargetVertPos,DevApprox.ConnectivityTris);

//        InitVertLaplacianError();
//        ScalarType MaxLapValue=MaxTHRLapErr*AvgLen;
//        Geo::GetColorByScalar<ScalarType>(VertLaplacianErrorNorm,MaxLapValue,0,VertColor);
//    }

    void GetFaceColorByDistance(std::vector<Geo::Point3<ScalarType> > &FaceColor)
    {
        std::vector<Geo::Point3<ScalarType> > VertColor;
        GetVertColorByDistance(VertColor);
        InterpolatePerFace(VertColor,DevApprox.ConnectivityTris,FaceColor);
    }

//    void GetFaceColorByLaplacianError(std::vector<Geo::Point3<ScalarType> > &FaceColor)
//    {
//        std::vector<Geo::Point3<ScalarType> > VertColor;
//        GetVertColorByLaplacianError(VertColor);
//        InterpolatePerFace(VertColor,DevApprox.Connectivity,FaceColor);
//    }


    void GetStatsTargetUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
                                    ScalarType &MaxDist,ScalarType &AVGDist,
                                    bool Normalized=false)
    {
        InitUVFaceTargetDirtortion(DType);
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end());
        MaxDist=(*maxElement);
        AVGDist =0;
        for (size_t i=0;i<UVFaceTargetDirtortion.size();i++)
            AVGDist+=UVFaceTargetDirtortion[i];
        AVGDist/= (ScalarType)UVFaceTargetDirtortion.size();
        //static_cast<ScalarType>(std::accumulate(UVFaceTargetDirtortion.begin(), UVFaceTargetDirtortion.end(), 0)) / (ScalarType)UVFaceTargetDirtortion.size();
        if (Normalized)
        {
            ScalarType MaxV=GetMaxUVDistortionVal(DType);
            MaxDist/=MaxV;
            AVGDist/=MaxV;
        }
    }

    void GetStatsSolvedUVDistortion(typename Geo::UVDistortion<ScalarType>::DistType DType,
                                    ScalarType &MaxDist,ScalarType &AVGDist,
                                    bool Normalized=false)
    {
        InitUVFaceSolvedDirtortion(DType);
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end());
        MaxDist=(*maxElement);
        //AVGDist = static_cast<ScalarType>(std::accumulate(UVFaceSolvedDirtortion.begin(), UVFaceSolvedDirtortion.end(), 0)) / (ScalarType)UVFaceSolvedDirtortion.size();
        AVGDist =0;
        for (size_t i=0;i<UVFaceSolvedDirtortion.size();i++)
            AVGDist+=UVFaceSolvedDirtortion[i];
        AVGDist/= (ScalarType)UVFaceSolvedDirtortion.size();
        if (Normalized)
        {
            ScalarType MaxV=GetMaxUVDistortionVal(DType);
            MaxDist/=MaxV;
            AVGDist/=MaxV;
            //std::cout<<"AVG2:"<<AVGDist<<std::endl;
        }
    }

    void GetStatsVertDistance(ScalarType &MaxDist,
                              ScalarType &AVGDist,
                              bool Normalized=false)
    {
        InitVertDistanceError();
        typename std::vector<ScalarType>::iterator maxElement = std::max_element(VertDistanceError.begin(), VertDistanceError.end());
        MaxDist=(*maxElement);
        //AVGDist = static_cast<ScalarType>(std::accumulate(VertDistanceError.begin(), VertDistanceError.end(), 0)) / (ScalarType)VertDistanceError.size();
        for (size_t i=0;i<VertDistanceError.size();i++)
            AVGDist+=VertDistanceError[i];
        AVGDist/= (ScalarType)VertDistanceError.size();
        if (Normalized)
        {
            ScalarType MaxDistValue=MaxTHRDistanceErr*DevApprox.MeshBox.Diag();
            MaxDist/=MaxDistValue;
            AVGDist/=MaxDistValue;
        }
    }

//    void GetStatsVertLaplacianError(ScalarType &MaxDist,
//                                    ScalarType &AVGDist,
//                                    bool Normalized=false)
//    {
//        InitVertLaplacianError();
//        typename std::vector<ScalarType>::iterator maxElement = std::max_element(VertLaplacianErrorNorm.begin(), VertLaplacianErrorNorm.end());
//        MaxDist=(*maxElement);
//        //AVGDist = static_cast<ScalarType>(std::accumulate(VertLaplacianErrorNorm.begin(), VertLaplacianErrorNorm.end(), 0)) / (ScalarType)VertLaplacianErrorNorm.size();
//        for (size_t i=0;i<VertLaplacianErrorNorm.size();i++)
//            AVGDist+=VertLaplacianErrorNorm[i];
//        AVGDist/= (ScalarType)VertLaplacianErrorNorm.size();
//        if (Normalized)
//        {
//            ScalarType AvgLen=AvgEdgeLen(DevApprox.TargetVertPos,DevApprox.ConnectivityTris);
//            ScalarType MaxLapValue=MaxTHRLapErr*AvgLen;
//            MaxDist/=MaxLapValue;
//            AVGDist/=MaxLapValue;
//        }
//    }


    DevelopableStatistics(DevelopableApproximation<ScalarType> &_DevApprox):
        DevApprox(_DevApprox)
    {
        MaxTHRJacDist=2;
        MaxTHRAreaDist=0.025;
        MaxTHREdgeDist=0.025;
        MaxTHRAngleDist=0.025;
        MaxTHRDistanceErr=0.05;
        //MaxTHRLapErr=0.25;

    }

};

#endif
