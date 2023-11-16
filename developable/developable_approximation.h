#ifndef DEVELOPABLE_APPROXIMATION
#define DEVELOPABLE_APPROXIMATION

#include <connectivity.h>
#include <point3.h>
#include <arap.h>
#include <UV_multi_patch_param.h>
#include "GL_functions/GLDrawMesh.h"
#include "developable_contraints.h"
#include <box3.h>
#include <best_rotation.h>
#include <cotangent.h>
#include <solve/least_squares_lin_constraint_solver.h>
#include <Space_Query/triangle_grid_3D.h>

template <class ScalarType>
class DevelopableApproximation
{
public:
    enum DevelopDirMode{DevDirNone,DevDirU,DevDirV};
    enum WeightType{WTUniform,WTCotangentTarget};//,WTCotangentDevelopable};
    enum SolveType{STLaplacian,STNearest};
    enum ParamType{PTArap,PTConformal};

    //the input mesh
    std::vector<std::vector<int> > &ConnectivityQuad;
    std::vector<Geo::Point3<ScalarType > > &TargetVertPos;
    std::vector<Geo::Point3<ScalarType > > &SolvedVertPos;
    //the returned UV
    std::vector<Geo::Point2<ScalarType> >  &SolvedVertPosUV;

    //the initial one to find constraint
    std::vector<Geo::Point2<ScalarType> >  RestVertPosUV;

    //this has to be splitted into tris to final parametrization and arap
    std::vector<std::vector<int> > ConnectivityTris;

    //current direction choosen per patch
    std::vector<DevelopDirMode> PerCompDDMode;

    //the box of the total mesh
    Geo::Box3<ScalarType> MeshBox;

private:

    //per component linear constraints on U or V
    std::vector<std::vector<Geo::LinearConstraint<ScalarType> > > PerCompLinConstrU,PerCompLinConstrV;
    //per component constraints edge on U or V for visualization
    std::vector< std::vector<std::pair<int,int> > > PerCompConstrEdgeVisU,PerCompConstrEdgeVisV;
    //the total set of linear constraint
    std::vector<Geo::LinearConstraint<ScalarType> > LinConstr;

    std::vector<Geo::LinearConstraint<ScalarType> > SeamConstraints;

    //the arap solver
    Geo::ARAP<ScalarType> ArapSolver;

    ParamType PType;

    void AddProximityConstraints()
    {
        ScalarType PoximityWeight=1;
        for (size_t i=0;i<TargetVertPos.size();i++)
            for (size_t j=0;j<3;j++)
            {
                Geo::LinearConstraint<ScalarType> Constr;
                Constr.RHSide=TargetVertPos[i].V(j);
                Constr.Weight=PoximityWeight;
                Geo::VarTerm<ScalarType> Var(i,j,1);
                Constr.LHSide.push_back(Var);
                LinConstr.push_back(Constr);
            }
    }

    void UpdateArapStep()
    {
        std::vector<int> Fixed;
        std::vector<Geo::Point3<ScalarType> > FixPos;

        switch(WTMode)
        {
        case WTUniform:
        {
            std::vector<std::vector<ScalarType> > Weight;
            Geo::SetUniformLaplacianWeightForMesh(ConnectivityTris,TargetVertPos.size(),Weight);
            ArapSolver.Init(TargetVertPos,ConnectivityTris,Fixed,LinConstr,Weight);
            break;
        }
        case WTCotangentTarget:
        {
            ArapSolver.Init(TargetVertPos,ConnectivityTris,Fixed,LinConstr);
            break;
        }
        default:
        {
            assert(0);
        }
        }

        ArapSolver.IterateUntilConvergence(SolvedVertPos,FixPos,
                                           MeshBox.Diag()*0.001,20,
                                           false,RotationCorrection);
    }

    void UpdateClosestStep()
    {
        AddProximityConstraints();
        Geo::LinearConstraintLeastSQSolver<ScalarType> LinSqSolver;
        LinSqSolver.Init(LinConstr);
        std::vector<ScalarType> Solution;
        LinSqSolver.Solve(Solution);
        for (size_t i=0;i<SolvedVertPos.size();i++)
        {
            int IndexX=(i*3);
            int IndexY=IndexX+1;
            int IndexZ=IndexX+2;
            ScalarType ValX=Solution[IndexX];
            ScalarType ValY=Solution[IndexY];
            ScalarType ValZ=Solution[IndexZ];
            SolvedVertPos[i]=Geo::Point3<ScalarType >(ValX,ValY,ValZ);
        }
    }

    void UpdateParametrization()
    {
        bool has_param=false;
        if (PType==PTConformal)
            has_param=Geo::UVMultiPatchParam<ScalarType>::LeastSquaresConformal(SolvedVertPos,ConnectivityTris,SolvedVertPosUV);
        else
            has_param=Geo::UVMultiPatchParam<ScalarType>::Arap(SolvedVertPos,ConnectivityTris,SolvedVertPosUV);

        assert(has_param);
    }


    void AddDevelopConstraints(int &indexComp)
    {
        assert(indexComp>=0);
        assert(indexComp<PerCompLinConstrU.size());

        if (PerCompDDMode[indexComp]==DevDirU)
            LinConstr.insert(LinConstr.end(),
                             PerCompLinConstrU[indexComp].begin(),
                             PerCompLinConstrU[indexComp].end());

        if (PerCompDDMode[indexComp]==DevDirV)
            LinConstr.insert(LinConstr.end(),
                             PerCompLinConstrV[indexComp].begin(),
                             PerCompLinConstrV[indexComp].end());
    }

    int WichComponent(const std::pair<int,int> &VertPair,
                      const std::vector<int> &PerVertComp)
    {
        int Vert0=VertPair.first;
        int Vert1=VertPair.second;
        assert(Vert0>=0);
        assert(Vert0<PerVertComp.size());
        assert(Vert1>=0);
        assert(Vert1<(int)PerVertComp.size());
        assert(Vert0!=Vert1);
        int RetComp=PerVertComp[Vert0];
        assert(RetComp>=0);
        assert(RetComp==PerVertComp[Vert1]);
        return (RetComp);
    }

    int WichComponent(const Geo::LinearConstraint<ScalarType> &Constr,
                      const std::vector<int> &PerVertComp)
    {
        int Vert0=Constr.LHSide[0].IndexVar;
        assert(Vert0>=0);
        assert(Vert0<PerVertComp.size());
        int RetComp=PerVertComp[Vert0];
        assert(RetComp>=0);
        //then check
        for (size_t i=0;i<Constr.LHSide.size();i++)
        {
            int Vert_test=Constr.LHSide[i].IndexVar;
            assert(Vert_test>=0);
            assert(Vert_test<(int)PerVertComp.size());
            assert(RetComp==PerVertComp[Vert_test]);
        }
        return RetComp;
    }

    void InitDevConstraints()
    {
        UVDevelopableConstrFinder<ScalarType> DevConstrFinder;
        DevConstrFinder.DevelWeight=DevelWeight;

        //DevConstrFinder.InitFromQuadConnectivity(TargetVertPos,ConnectivityQuad);
        DevConstrFinder.InitFromUV(TargetVertPos,RestVertPosUV,ConnectivityQuad);

        //get all constraints
        std::vector<Geo::LinearConstraint<ScalarType> > AllConstrU,AllConstrV;
        DevConstrFinder.GetConstraints(UVDevelopableConstrFinder<ScalarType>::DDevU,AllConstrU);
        DevConstrFinder.GetConstraints(UVDevelopableConstrFinder<ScalarType>::DDevV,AllConstrV);

        std::vector<std::pair<int,int> > AllConstrEdgeVisU,AllConstrEdgeVisV;
        AllConstrEdgeVisU=DevConstrFinder.MarkedEdgesU;
        AllConstrEdgeVisV=DevConstrFinder.MarkedEdgesV;

        //get the different components
        std::vector<std::vector<int> > ComponentsF,ComponentsV;
        FFConnectedComponenent(ConnectivityQuad,ComponentsF,ComponentsV);
        NumComponents=ComponentsF.size();
        PerCompDDMode.clear();
        PerCompDDMode.resize(ComponentsF.size(),DevDirU);

        //then get which component per vertex
        std::vector<int> PerVertComp;
        PerVertComp.resize(TargetVertPos.size(),-1);
        for (size_t comp=0;comp<ComponentsV.size();comp++)
            for (size_t i=0;i<ComponentsV[comp].size();i++)
            {
                int IndexV=ComponentsV[comp][i];
                assert(IndexV>=0);
                assert(IndexV<PerVertComp.size());

                //not initialized so far
                assert(PerVertComp[IndexV]==-1);
                PerVertComp[IndexV]=comp;
            }

        //then map back the constraints per component
        int NumComponents=ComponentsF.size();

        PerCompLinConstrU.clear();
        PerCompLinConstrU.resize(NumComponents);
        for (size_t i=0;i<AllConstrU.size();i++)
        {
            int IndexC=WichComponent(AllConstrU[i],PerVertComp);
            assert(IndexC>=0);
            assert(IndexC<(int)PerCompLinConstrU.size());
            PerCompLinConstrU[IndexC].push_back(AllConstrU[i]);
        }

        PerCompLinConstrV.clear();
        PerCompLinConstrV.resize(NumComponents);
        for (size_t i=0;i<AllConstrV.size();i++)
        {
            int IndexC=WichComponent(AllConstrV[i],PerVertComp);
            assert(IndexC>=0);
            assert(IndexC<(int)PerCompLinConstrV.size());
            PerCompLinConstrV[IndexC].push_back(AllConstrV[i]);
        }

        //then map back the edges for visualization
        PerCompConstrEdgeVisU.clear();
        PerCompConstrEdgeVisU.resize(NumComponents);
        for (size_t i=0;i<AllConstrEdgeVisU.size();i++)
        {
            int IndexC=WichComponent(AllConstrEdgeVisU[i],PerVertComp);
            assert(IndexC>=0);
            assert(IndexC<(int)PerCompConstrEdgeVisU.size());
            PerCompConstrEdgeVisU[IndexC].push_back(AllConstrEdgeVisU[i]);
        }

        PerCompConstrEdgeVisV.clear();
        PerCompConstrEdgeVisV.resize(NumComponents);
        for (size_t i=0;i<AllConstrEdgeVisV.size();i++)
        {
            int IndexC=WichComponent(AllConstrEdgeVisV[i],PerVertComp);
            assert(IndexC>=0);
            assert(IndexC<(int)PerCompConstrEdgeVisV.size());
            PerCompConstrEdgeVisV[IndexC].push_back(AllConstrEdgeVisV[i]);
        }
    }

    //THIS HAS TO BE CHANGED WITH BARYCENTRIC CONSTRAINTS IN CASE NOT MATCHING ON BOUNDARY
    void InitSeamConstraints()
    {
        ScalarType WeightSeamConstr=100000;
        SeamConstraints.clear();

        std::map<Geo::Point3<ScalarType>,std::vector<int> > PosVert;
        for (size_t i=0;i<TargetVertPos.size();i++)
            PosVert[TargetVertPos[i]].push_back(i);

        typename std::map<Geo::Point3<ScalarType>,std::vector<int> >::const_iterator IteMap;
        for (IteMap=PosVert.begin();IteMap!=PosVert.end();IteMap++)
        {
            std::vector<int> CurrV=(*IteMap).second;
            assert(CurrV.size()>0);
            if (CurrV.size()==1)continue;
            for (size_t i=0;i<CurrV.size();i++)
                for (size_t j=0;j<CurrV.size();j++)
                {
                    if (i>=j)continue;
                    //if (i==j)continue;
                    int IndexV0=CurrV[i];
                    int IndexV1=CurrV[j];
                    assert(IndexV0>=0);
                    assert(IndexV1>=0);
                    assert(IndexV0<TargetVertPos.size());
                    assert(IndexV1<TargetVertPos.size());
                    assert(IndexV0!=IndexV1);
                    //for each component
                    for (size_t c=0;c<3;c++)
                    {
                        Geo::LinearConstraint<ScalarType> Constr;
                        Constr.Weight=WeightSeamConstr;
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
                        Constr.RHSide=0;
                        SeamConstraints.push_back(Constr);
                    }
                }
        }
    }


    bool RotationCorrection;
    ScalarType DevelWeight;

    WeightType WTMode;
    SolveType SType;
    int NumComponents;

    ScalarType MisalignRatio(const Geo::Point3<ScalarType> &Dir0,
                             const Geo::Point3<ScalarType> &Dir1,
                             const ScalarType &K)
    {
        Geo::Point3<ScalarType> Dir0T=Dir0;
        Geo::Point3<ScalarType> Dir1T=Dir1;
        Dir0T.Normalize();
        Dir1T.Normalize();
        ScalarType DotVal=fabs(Geo::Dot(Dir0T,Dir1T));
        return ((1-DotVal)*K);
    }

    ScalarType GetCrossRatio(const Geo::Point3<ScalarType> &DirU,
                             const Field::CrossF<ScalarType> &Cross)
    {
        //        std::cout<<"K0:"<<Cross.K[0]<<std::endl;
        //        std::cout<<"K1:"<<Cross.K[1]<<std::endl;
        ScalarType Val0=MisalignRatio(DirU,Cross.D[0],fabs(Cross.K[0]));
        ScalarType Val1=MisalignRatio(DirU,Cross.D[1],fabs(Cross.K[1]));
        return (Val0+Val1);
    }

//    void InitBestDevelopableDirection(const std::vector<Field::CrossF<ScalarType> > &VertCurv)
//    {

//        assert(PerCompDDMode.size()==PerCompConstrEdgeVisU.size());
//        for (size_t i=0;i<PerCompConstrEdgeVisU.size();i++)
//        {
//            ScalarType RatioU=0;
//            ScalarType RatioV=0;
//            for (size_t j=0;j<PerCompConstrEdgeVisU[i].size();j++)
//            {
//                int IndexV0=PerCompConstrEdgeVisU[i][j].first;
//                int IndexV1=PerCompConstrEdgeVisU[i][j].second;

//                assert(IndexV0>=0);
//                assert(IndexV1>=0);
//                assert(IndexV0<TargetVertPos.size());
//                assert(IndexV1<(int)TargetVertPos.size());
//                assert(IndexV0<(int)VertCurv.size());
//                assert(IndexV1<(int)VertCurv.size());

//                Geo::Point3<ScalarType> DirU=TargetVertPos[IndexV0]-TargetVertPos[IndexV1];
//                DirU.Normalize();
//                RatioU+=GetCrossRatio(DirU,VertCurv[IndexV0]);
//                RatioU+=GetCrossRatio(DirU,VertCurv[IndexV1]);
//            }

//            for (size_t j=0;j<PerCompConstrEdgeVisV[i].size();j++)
//            {
//                int IndexV0=PerCompConstrEdgeVisV[i][j].first;
//                int IndexV1=PerCompConstrEdgeVisV[i][j].second;

//                assert(IndexV0>=0);
//                assert(IndexV1>=0);
//                assert(IndexV0<(int)TargetVertPos.size());
//                assert(IndexV1<(int)TargetVertPos.size());
//                assert(IndexV0<(int)VertCurv.size());
//                assert(IndexV1<(int)VertCurv.size());

//                Geo::Point3<ScalarType> DirV=TargetVertPos[IndexV0]-TargetVertPos[IndexV1];
//                DirV.Normalize();
//                RatioV+=GetCrossRatio(DirV,VertCurv[IndexV0]);
//                RatioV+=GetCrossRatio(DirV,VertCurv[IndexV1]);
//            }
//            //            std::cout<<"Ratio U:"<<RatioU<<std::endl;
//            //            std::cout<<"Ratio V:"<<RatioV<<std::endl;
//            if (RatioU>RatioV)
//                PerCompDDMode[i]=DevDirU;
//            else
//                PerCompDDMode[i]=DevDirV;
//        }
//        //std::vector<std::pair<ScalarType,ScalarType> >
//    }

    ScalarType RatioBending(const std::vector<std::pair<int,int> > &EdgesPoly)
    {
        ScalarType RetVal=0;
        std::vector<std::vector<int> > VertNeigh(TargetVertPos.size());
        for (size_t j=0;j<EdgesPoly.size();j++)
        {
            int IndexV0=EdgesPoly[j].first;
            int IndexV1=EdgesPoly[j].second;

            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<TargetVertPos.size());
            assert(IndexV1<(int)TargetVertPos.size());
            VertNeigh[IndexV0].push_back(IndexV1);
            VertNeigh[IndexV1].push_back(IndexV0);
        }

        for (size_t i=0;i<VertNeigh.size();i++)
        {
            if (VertNeigh[i].size()<2)continue;
            int IndexV0=VertNeigh[i][0];
            int IndexV1=i;
            int IndexV2=VertNeigh[i][1];

            assert(IndexV0!=IndexV2);
            assert(IndexV0!=IndexV1);
            assert(IndexV1!=IndexV2);
            assert(IndexV0<TargetVertPos.size());
            assert(IndexV1<TargetVertPos.size());
            assert(IndexV2<TargetVertPos.size());
            Geo::Point3<ScalarType> P0=TargetVertPos[IndexV0];
            Geo::Point3<ScalarType> P1=TargetVertPos[IndexV1];
            Geo::Point3<ScalarType> P2=TargetVertPos[IndexV2];
            ScalarType Dist3D_0=(P0-P1).Norm()+(P1-P2).Norm();
            ScalarType Dist3D_1=(P0-P2).Norm();
            RetVal+=fabs(Dist3D_0-Dist3D_1);
        }
        return RetVal;
    }



    void GLDrawConstraints(int IndexC,const Geo::Point3<ScalarType> Col,bool DrawUV=false)const
    {
        assert(IndexC>=0);
        assert(IndexC<(int)PerCompConstrEdgeVisU.size());
        assert(IndexC<(int)PerCompConstrEdgeVisV.size());

        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glDisable(GL_LIGHTING);
        glLineWidth(4);
        glDepthRange(0,0.9999);
        //glColor3f(1.f,1.f,0);
        //GLDraw::glColor(Col);
        if (PerCompDDMode[IndexC]==DevDirU)
        {
            if (!DrawUV)
                GLDraw::GLDrawEdges<ScalarType>(SolvedVertPos,PerCompConstrEdgeVisU[IndexC]
                                                ,(ScalarType)4,Col);
            else
                GLDraw::GLDrawEdges<ScalarType>(SolvedVertPosUV,PerCompConstrEdgeVisU[IndexC]
                                                ,(ScalarType)4,Col);
        }

        if (PerCompDDMode[IndexC]==DevDirV)
        {
            if (!DrawUV)
                GLDraw::GLDrawEdges<ScalarType>(SolvedVertPos,PerCompConstrEdgeVisV[IndexC],
                                                (ScalarType)4,Col);
            else
                GLDraw::GLDrawEdges<ScalarType>(SolvedVertPosUV,PerCompConstrEdgeVisV[IndexC]
                                                ,(ScalarType)4,Col);
        }
        glPopAttrib();
    }

public:

    void InitBestDevelopableDirection()
    {

        assert(PerCompDDMode.size()==PerCompConstrEdgeVisU.size());
        for (size_t i=0;i<PerCompConstrEdgeVisU.size();i++)
        {
            ScalarType RatioU=RatioBending(PerCompConstrEdgeVisU[i]);
            ScalarType RatioV=RatioBending(PerCompConstrEdgeVisV[i]);

            std::cout<<"Ratio U:"<<RatioU<<std::endl;
            std::cout<<"Ratio V:"<<RatioV<<std::endl;

            if (RatioU>RatioV)
                PerCompDDMode[i]=DevDirV;
            else
                PerCompDDMode[i]=DevDirU;
        }

    }

    void OptimizationStep(bool AddSeamsConstr=true,bool writeDBG=true)
    {
        if (writeDBG)
            std::cout<<"Collecting Constraints"<<std::endl;

        LinConstr.clear();
        for (int i=0;i<(int)PerCompDDMode.size();i++)
        {
            if ((DevelWeight>0)&&(PerCompDDMode[i]!=DevDirNone))
                AddDevelopConstraints(i);
        }
        if (AddSeamsConstr)
        {
            LinConstr.insert(LinConstr.end(),
                             SeamConstraints.begin(),
                             SeamConstraints.end());
        }

        if (writeDBG)
            std::cout<<"Solving Positions"<<std::endl;

        if (SType==STLaplacian)
            UpdateArapStep();
        else
            UpdateClosestStep();

//        if (writeDBG)
//            std::cout<<"Updating Parametrization "<<std::endl;

//        UpdateParametrization();

//        if (writeDBG)
//            std::cout<<"Global Alignment "<<std::endl;

        Geo::PointMatch<ScalarType>::TrasformRigidMatch(TargetVertPos,SolvedVertPos);

        if (writeDBG)
            std::cout<<"Done "<<std::endl;
    }

    void GLDrawConstraints(int IndexSelected=-1,bool DrawUV=false)const
    {
        assert(PerCompConstrEdgeVisU.size()==PerCompConstrEdgeVisV.size());
        for (size_t i=0;i<PerCompConstrEdgeVisU.size();i++)
        {
            if (i==IndexSelected)
                GLDrawConstraints(i,Geo::Point3<ScalarType>(1,0,0),DrawUV);
            else
                GLDrawConstraints(i,Geo::Point3<ScalarType>(1,1,0),DrawUV);
        }
    }

    void Init()
    {
        RestVertPosUV=SolvedVertPosUV;
        SplitQuadIntoTris(TargetVertPos,ConnectivityQuad,ConnectivityTris);
        MeshBox.Init(TargetVertPos);
        InitDevConstraints();
//        InitSeamConstraints();
    }

    DevelopableApproximation(std::vector<Geo::Point3<ScalarType > > &_TargetVertPos,
                             std::vector<Geo::Point3<ScalarType > > &_SolvedVertPos,
                             std::vector<std::vector<int> > &_ConnectivityQuad,
                             std::vector<Geo::Point2<ScalarType> >  &_SolvedVertPosUV):
                             TargetVertPos(_TargetVertPos),
                             SolvedVertPos(_SolvedVertPos),
                             ConnectivityQuad(_ConnectivityQuad),
                             SolvedVertPosUV(_SolvedVertPosUV)
    {
        RotationCorrection=false;
        DevelWeight=1000;
        WTMode=WTCotangentTarget;
        SType=STNearest;
        PType=PTConformal;
        NumComponents=0;
    }
};
#endif
