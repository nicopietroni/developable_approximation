#ifndef DEVELOPABLE_APPROXIMATION
#define DEVELOPABLE_APPROXIMATION

#include <connectivity.h>
#include <iostream>
#include <point3.h>
#include <box3.h>
#include <laplacian_solve.h>
#include <cotangent.h>
#include <solve/least_squares_lin_constraint_solver.h>
#include <smooth_mesh.h>
#include "developable_patch.h"
#include <pos3.h>
#include <best_rotation.h>
#include "fitting_points.h"
#include "developable_remesh.h"
#include "polyline3.h"
//#include "cubic_spline.h"

template <class ScalarType>
class DevelopableApproximation
{

    typedef typename DevelopablePatch<ScalarType>::BendingConstr BendingConstrType;

public:

    enum WeightType{WTUniform,WTCotangentTarget};
    enum VertType{VTInternal,VTRuling,VTAll};

    //the input mesh
    std::vector<Geo::Point3<ScalarType > > &TargetVertPos;
    std::vector<Geo::Point3<ScalarType > > &SolvedVertPos;
    std::vector<std::vector<int> > &ConnectivityMesh;
    std::vector<std::pair<int,int> > &DevelopEdges;
    std::vector<BendingConstrType> &BendingConstr;

    //the box of the total mesh
    Geo::Box3<ScalarType> MeshBox;

    //keeping shape terms
    ScalarType LaplacianWeight;
    VertType LaplacianVert;

    ScalarType ProximityWeight;
    VertType ProximityVert;

    //developability weight
    ScalarType DevelWeight;

    //fixing terms
    ScalarType WeightSideAnchor;
    ScalarType WeightSeamConstr;
    ScalarType WeightFixedConstr;

    //smoothing terms
    ScalarType WeightBorderSmooth;
    bool BilaplacianBorder;
    ScalarType BendingSmoothWeight;
    bool AdaptiveBend;  
    // if true the adaptive factor is inverted: stronger bending smoothness on
    // the anisotropic patches (well defined rulings), weaker on the isotropic ones
    bool AdaptiveBendInverse=false;
    // NEW (final optimization): with WeightFixedConstr = 0 the patch corners
    // had no constraint at all (not fixed, no anchor, no proximity, skipped by
    // the border smoothing) and drifted, making a hook in the border near
    // them; they are attracted to the target with this weight (0: old)
    ScalarType WeightCornerProximity=0;
    // NEW (final optimization): the border smoothing stencil does not cross
    // the corners of the patch (it smoothed the corner away, pulling its
    // neighbours); the T-junctions where the patch border goes straight are
    // still crossed (false: old)
    bool BorderSmoothStopAtCorners=false;
    // the corners (fixed positions of the last Init), kept by FinalReproject
    std::set<Geo::Point3<ScalarType> > CornerPosSet;
    // border smoothing in FinalReproject, after the solve (true: old)
    bool FinalReprojectSmoothBorder=false;
    
private:

    std::vector<bool> HasDevelopConstr;

    //the total set of linear constraint
    std::vector<Geo::LinearConstraint<ScalarType> > LinConstr;


    void InitHasDevelopConstr()
    {
        HasDevelopConstr.clear();
        HasDevelopConstr.resize(TargetVertPos.size(),false);
        for (int i=0;i<DevelopEdges.size();i++)
        {
            int IndexV0=DevelopEdges[i].first;
            int IndexV1=DevelopEdges[i].second;
            assert(IndexV0>=0);
            assert(IndexV1>=0);
            assert(IndexV0<TargetVertPos.size());
            assert(IndexV1<TargetVertPos.size());
            HasDevelopConstr[IndexV0]=true;
            HasDevelopConstr[IndexV1]=true;
        }
    }

    void AddDevelopConstraints()
    {
        std::vector<std::vector<int> > Kernel;
        Geo::FindVertexStar(ConnectivityMesh,TargetVertPos.size(),Kernel);

        std::set<std::pair<int,int> > DevelopEdgesSet(DevelopEdges.begin(),DevelopEdges.end());

        for (int i=0;i<TargetVertPos.size();i++)
        {
            if (!HasDevelopConstr[i])continue;
            Geo::Point3<ScalarType> CurrP=TargetVertPos[i];

            std::vector<int> DevENeigh;
            for (size_t j=0;j<Kernel[i].size();j++)
            {
                int IndexN=Kernel[i][j];
                std::pair<int,int> Entry(std::min(i,IndexN),std::max(i,IndexN));
                if (DevelopEdgesSet.count(Entry)==0)continue;
                DevENeigh.push_back(IndexN);
            }
            if (DevENeigh.size()!=2)continue;//one or multiple lines no manage
            assert(DevENeigh[0]!=DevENeigh[1]);
            int IndexV0=DevENeigh[0];
            int IndexV1=DevENeigh[1];
            assert(IndexV0!=IndexV1);

            Geo::Point3<ScalarType> P0=TargetVertPos[IndexV0];
            Geo::Point3<ScalarType> P1=TargetVertPos[IndexV1];
            ScalarType D0=(CurrP-P0).Norm();
            ScalarType D1=(CurrP-P1).Norm();
            ScalarType W1=D0/(D0+D1);
            ScalarType W0=1-W1;

            //for each component (x,y,z)
            for (size_t k=0;k<3;k++)
            {
                Geo::LinearConstraint<ScalarType> Constr;

                //set RHS
                Constr.RHSide=0;

                //put the vertex itself
                size_t IndexVar=i;
                size_t Comp=k;
                ScalarType Weight=-1;
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexVar,Comp,Weight));

                //put the neighbours
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,Comp,W0));
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,Comp,W1));
                Constr.Weight=DevelWeight;
                LinConstr.push_back(Constr);
            }
        }
    }

    void AddProximityConstraints(const std::vector<Geo::Point3<ScalarType> > &FixedPos,
                                 const std::vector<Geo::Point3<ScalarType> > &AnchorPos)
    {
        std::set<Geo::Point3<ScalarType> > FixedPosSet(FixedPos.begin(),FixedPos.end());
        std::set<Geo::Point3<ScalarType> > AnchorPosSet(AnchorPos.begin(),AnchorPos.end());

        for (size_t i=0;i<TargetVertPos.size();i++)
        {
            if (FixedPosSet.count(TargetVertPos[i])>0)
            {
                for (size_t j=0;j<3;j++)
                {
                    Geo::LinearConstraint<ScalarType> Constr;
                    Constr.RHSide=TargetVertPos[i].V(j);
                    // Constr.Weight=WeightFixedConstr;
                    Constr.Weight=std::max(WeightFixedConstr,WeightCornerProximity);
                    Geo::VarTerm<ScalarType> Var(i,j,1);
                    Constr.LHSide.push_back(Var);
                    LinConstr.push_back(Constr);
                }
                continue;
            }
            if ((AnchorPosSet.count(TargetVertPos[i])>0)&&(WeightSideAnchor>0))
            {
                for (size_t j=0;j<3;j++)
                {
                    Geo::LinearConstraint<ScalarType> Constr;
                    Constr.RHSide=TargetVertPos[i].V(j);
                    Constr.Weight=WeightSideAnchor;
                    Geo::VarTerm<ScalarType> Var(i,j,1);
                    Constr.LHSide.push_back(Var);
                    LinConstr.push_back(Constr);
                }
                continue;
            }
            if ((ProximityVert==VTInternal)&&(HasDevelopConstr[i]))continue;
            if ((ProximityVert==VTRuling)&&(!HasDevelopConstr[i]))continue;
            for (size_t j=0;j<3;j++)
            {
                Geo::LinearConstraint<ScalarType> Constr;
                Constr.RHSide=TargetVertPos[i].V(j);
                Constr.Weight=ProximityWeight;
                Geo::VarTerm<ScalarType> Var(i,j,1);
                Constr.LHSide.push_back(Var);
                LinConstr.push_back(Constr);
            }
        }
    }

    void AddLaplacianConstraints(bool OriginalLapl=false)
    {
        std::vector<std::vector<int> > Kernel;
        Geo::FindVertexStar(ConnectivityMesh,TargetVertPos.size(),Kernel);
        std::vector< std::vector<Geo::Point3<ScalarType> > > Laplacian;
        std::vector<std::vector<ScalarType> > Weights;

        Geo::FindLaplaciaDataForMesh<ScalarType>(TargetVertPos,ConnectivityMesh,Kernel,
                                                 Laplacian,Weights,MT_Triangle,true);

       
        for (size_t i=0;i<TargetVertPos.size();i++)
        {
            if ((LaplacianVert==VTInternal)&&(HasDevelopConstr[i]))continue;
            if ((LaplacianVert==VTRuling)&&(!HasDevelopConstr[i]))continue;
            //if (HasDevelopConstr[i])continue;

            for (size_t k=0;k<3;k++)
            {
                Geo::LinearConstraint<ScalarType> Constr;

                //set RHS
                Constr.RHSide=0;

                ScalarType TotW=0;
                size_t IndexVar=i;
                size_t Comp=k;
                for (size_t n=0;n<Kernel[IndexVar].size();n++)
                {
                    int IndexVarNeigh=Kernel[IndexVar][n];
                    ScalarType NeighW=Weights[i][n];
                    // if (isnan(NeighW)||(isinf(NeighW)))
                    // {
                    //     std::cout<<"Error Laplacian Weight"<<std::endl;
                    //     exit(0);
                    // }
                                       Geo::Point3<ScalarType> CurrLap=Laplacian[i][n];
                                       Constr.RHSide+=(CurrLap.V(Comp)*NeighW);
                    //Constr.RHSide=0;

                    Geo::VarTerm<ScalarType> Var(IndexVarNeigh,Comp,-NeighW);
                    Constr.LHSide.push_back(Var);

                    TotW+=NeighW;
                }

                //put the vertex itself
                ScalarType Weight=TotW;
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexVar,Comp,Weight));

                Constr.Weight=LaplacianWeight;
                LinConstr.push_back(Constr);
            }
        }
    }

    void AddSeamConstraints()
    {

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
                    assert(IndexV0<(int)TargetVertPos.size());
                    assert(IndexV1<(int)TargetVertPos.size());
                    assert(IndexV0!=IndexV1);
                    //for each component
                    for (size_t c=0;c<3;c++)
                    {
                        Geo::LinearConstraint<ScalarType> Constr;
                        Constr.Weight=WeightSeamConstr;
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
                        Constr.RHSide=0;
                        LinConstr.push_back(Constr);
                        //std::cout<<"ADDDED"<<std::endl;
                    }
                }
        }
    }

    //    void AddBoundarySmoothConstr()//const std::vector<Geo::Point3<ScalarType> > &BoundaryPos)
    //    {
    //        if (WeightBorderSmooth==0)return;
    //        std::vector<std::pair<int,int> > BorderE;
    //        Geo::getBorderEdges(ConnectivityMesh,BorderE);

    //        for (size_t i=0;i<BorderE.size();i++)
    //        {
    //            int IndexV0=BorderE[i].first;
    //            int IndexV1=BorderE[i].second;
    //            for (size_t c=0;c<3;c++)
    //            {
    //                Geo::LinearConstraint<ScalarType> Constr;
    //                Constr.Weight=WeightBorderSmooth;
    //                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
    //                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
    //                Constr.RHSide=0;
    //                LinConstr.push_back(Constr);
    //            }
    //        }
    //    }

    // the vertex Seq[Idx] of a patch border is a corner of the patch: one of
    // the fixed positions where the border turns (a T-junction where the
    // border goes straight is not a corner of this patch)
    bool IsPatchCorner(const std::vector<int> &Seq, int Idx,
                       const std::set<Geo::Point3<ScalarType> > &FixedPosSet) const
    {
        int SizeB=Seq.size();
        Geo::Point3<ScalarType> P=TargetVertPos[Seq[Idx]];
        if (FixedPosSet.count(P)==0)return false;
        Geo::Point3<ScalarType> D0=TargetVertPos[Seq[(Idx+SizeB-1)%SizeB]]-P;
        Geo::Point3<ScalarType> D1=TargetVertPos[Seq[(Idx+1)%SizeB]]-P;
        ScalarType L0=D0.Norm(),L1=D1.Norm();
        if ((L0==0)||(L1==0))return true;
        ScalarType CosA=Geo::Dot(D0,D1)/(L0*L1);
        // angle below 150 degrees
        return (CosA>cos(150*M_PI/180));
    }

    void AddBoundarySmoothConstr(const std::vector<Geo::Point3<ScalarType>> &FixedPos)
    {
        if (BilaplacianBorder)
        {
            std::set<Geo::Point3<ScalarType> > FixedPosSet(FixedPos.begin(),FixedPos.end());
            std::vector<std::vector<int > > BorderVIdx;
            getBorderSequncesVert(ConnectivityMesh,BorderVIdx);
            int numAdd=0;
            for (size_t i=0;i<BorderVIdx.size();i++)
                for (size_t j=0;j<BorderVIdx[i].size();j++)
                {
                    int SizeB=BorderVIdx[i].size();
                    int Ind0=(j+(SizeB-2))%SizeB;
                    int Ind1=(j+(SizeB-1))%SizeB;
                    int Ind2=j;
                    int Ind3=(j+1)%SizeB;
                    int Ind4=(j+2)%SizeB;

                    int VInd0=BorderVIdx[i][Ind0];
                    int VInd1=BorderVIdx[i][Ind1];
                    int VInd2=BorderVIdx[i][Ind2];
                    int VInd3=BorderVIdx[i][Ind3];
                    int VInd4=BorderVIdx[i][Ind4];

                    //Geo::Point3<ScalarType> Pos0=TargetVertPos[VInd1];
                    Geo::Point3<ScalarType> Pos1=TargetVertPos[VInd2];
                    //Geo::Point3<ScalarType> Pos2=TargetVertPos[VInd3];
                    //if (FixedPosSet.count(Pos0)>0)continue;
                    if (FixedPosSet.count(Pos1)>0)continue;
                    //if (FixedPosSet.count(Pos2)>0)continue;

                    // a neighbour is a corner of this patch: the 5 vertex
                    // stencil would cross it, the 3 vertex one ends on it
                    bool Corner1=false,Corner3=false;
                    if (BorderSmoothStopAtCorners)
                    {
                        Corner1=IsPatchCorner(BorderVIdx[i],Ind1,FixedPosSet);
                        Corner3=IsPatchCorner(BorderVIdx[i],Ind3,FixedPosSet);
                    }
                    if (Corner1&&Corner3)continue;

                    for (size_t c=0;c<3;c++)
                    {
                        Geo::LinearConstraint<ScalarType> Constr;
                        Constr.Weight=WeightBorderSmooth;

                        ScalarType TotW=0;
                        if (Corner1||Corner3)
                        {
                            Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd1,c,0.5));
                            Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd2,c,-1));
                            Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd3,c,0.5));
                        }
                        else
                        {
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd0,c,0.1));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd1,c,0.4));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd2,c,-1));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd3,c,0.4));
                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(VInd4,c,0.1));
                        }
                        Constr.RHSide=0;
                        LinConstr.push_back(Constr);
                        numAdd++;
                    }
                }
        }
        else
        {
            std::vector<std::pair<int,int> > BorderE;
            Geo::getBorderEdges(ConnectivityMesh,BorderE);

            for (size_t i=0;i<BorderE.size();i++)
            {
                int IndexV0=BorderE[i].first;
                int IndexV1=BorderE[i].second;
                for (size_t c=0;c<3;c++)
                {
                    Geo::LinearConstraint<ScalarType> Constr;
                    Constr.Weight=WeightBorderSmooth;
                    Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
                    Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
                    Constr.RHSide=0;
                    LinConstr.push_back(Constr);
                }
            }
        }
        //std::cout<<"**** Added Border Smooth"<<numAdd<<std::endl;
    }

    //    void AddBoundarySmoothConstr()//const std::vector<Geo::Point3<ScalarType> > &BoundaryPos)
    //    {
    //        if (WeightBorderSmooth==0)return;
    //        //        std::vector<std::pair<int,int> > BorderE;
    //        //        Geo::getBorderEdges(ConnectivityMesh,BorderE);
    //        std::vector<bool> IsB;
    //        Geo::getBorderVert(ConnectivityMesh,IsB);
    //        std::vector<std::vector<int> > Kernel;
    //        Geo::FindVertexStar(ConnectivityMesh,Kernel,0);
    //        //std::set<Geo::Point3<ScalarType> > BoundaryPosSet(BoundaryPos.begin(),BoundaryPos.end());

    //        //        for (size_t i=0;i<BorderE.size();i++)
    //        //        {
    //        //            int IndexV0=BorderE[i].first;
    //        //            int IndexV1=BorderE[i].second;
    //        //            //            Geo::Point3<ScalarType> P0=TargetVertPos[IndexV0];
    //        //            //            Geo::Point3<ScalarType> P1=TargetVertPos[IndexV1];
    //        //            //            if (BoundaryPosSet.count(P0)>0)continue;
    //        //            //            if (BoundaryPosSet.count(P1)>0)continue;
    //        //            for (size_t c=0;c<3;c++)
    //        //            {
    //        //                Geo::LinearConstraint<ScalarType> Constr;
    //        //                Constr.Weight=WeightBorderSmooth;
    //        //                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
    //        //                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
    //        //                Constr.RHSide=0;
    //        //                LinConstr.push_back(Constr);
    //        //                //std::cout<<"ADDDED"<<std::endl;
    //        //            }
    //        //        }
    //        for (size_t i=0;i<Kernel.size();i++)
    //        {
    //            int IndexV0=i;
    //            for (size_t j=0;j<Kernel[i].size();j++)
    //            {
    //                int IndexV1=Kernel[i][j];
    //                if (IndexV0==IndexV1)continue;
    //                if (IsB[IndexV0]&&IsB[IndexV1])
    //                    for (size_t c=0;c<3;c++)
    //                    {
    //                        Geo::LinearConstraint<ScalarType> Constr;
    //                        Constr.Weight=WeightBorderSmooth;
    //                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0,c,1));
    //                        Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1,c,-1));
    //                        Constr.RHSide=0;
    //                        LinConstr.push_back(Constr);
    //                        //std::cout<<"ADDDED"<<std::endl;
    //                    }
    //            }
    //        }

    //    }

    void AddBendingConstr()//bool weight_by_anisotropy)//const std::vector<Geo::Point3<ScalarType> > &BoundaryPos)
    {
        for (size_t i=0;i<BendingConstr.size();i++)
        {
            ScalarType l0=BendingConstr[i].Lambda[0];
            ScalarType l1=BendingConstr[i].Lambda[1];
            ScalarType l2=BendingConstr[i].Lambda[2];
            ScalarType alpha=BendingConstr[i].alpha;
            int IndexV0E0=BendingConstr[i].E[0].first;
            int IndexV1E0=BendingConstr[i].E[0].second;
            int IndexV0E1=BendingConstr[i].E[1].first;
            int IndexV1E1=BendingConstr[i].E[1].second;
            int IndexV0E2=BendingConstr[i].E[2].first;
            int IndexV1E2=BendingConstr[i].E[2].second;

            //CENTER     l1*(IndexV0E1)+(1-l1)*(IndexV1E1)
            //FIRST V    alpha*l0(IndexV0E0)+alpha*(1-l0)*(IndexV1E0)
            //SECOND V   (1-alpha)*l2(IndexV0E2)+(1-alpha)*(1-l2)(IndexV1E2)

            for (size_t c=0;c<3;c++)
            {
                Geo::LinearConstraint<ScalarType> Constr;
                // if (AdaptiveBend)
                //     Constr.Weight=BendingSmoothWeight*BendingConstr[i].Weight;
                if (AdaptiveBend)
                {
                    ScalarType AdaptW=BendingConstr[i].Weight;
                    if (AdaptiveBendInverse)AdaptW=1-AdaptW;
                    Constr.Weight=BendingSmoothWeight*AdaptW;
                }
                else
                    Constr.Weight=BendingSmoothWeight;

                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0E1,c,-l1));
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1E1,c,-(1-l1)));

                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0E0,c,alpha*l0));
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1E0,c,alpha*(1-l0)));

                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV0E2,c,(1-alpha)*l2));
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexV1E2,c,(1-alpha)*(1-l2)));
                Constr.RHSide=0;

                LinConstr.push_back(Constr);
            }
        }
    }

    //    void FixDevelopableVertices()
    //    {
    //        for (size_t i=0;i<TargetVertPos.size();i++)
    //        {
    //            if (!HasDevelopConstr[i])continue;
    //            for (size_t j=0;j<3;j++)
    //            {
    //                Geo::LinearConstraint<ScalarType> Constr;
    //                Constr.RHSide=TargetVertPos[i].V(j);
    //                Constr.Weight=DevelWeight;
    //                Geo::VarTerm<ScalarType> Var(i,j,1);
    //                Constr.LHSide.push_back(Var);
    //                LinConstr.push_back(Constr);
    //            }
    //        }
    //    }

    void AddProximityConstraints(const std::vector<int> &IndexV,
                                 std::vector<Geo::Point3<ScalarType> > &TargetP)
    {
      //std::cout<<"ADDING "<<IndexV.size()<<" constr "<<std::endl;
      for (size_t i=0;i<IndexV.size();i++)
        { 
            for (size_t j=0;j<3;j++)
            {
                Geo::LinearConstraint<ScalarType> Constr;
                Constr.RHSide=TargetP[i].V(j);
                Constr.Weight=100;
                Geo::VarTerm<ScalarType> Var(IndexV[i],j,1);
                Constr.LHSide.push_back(Var);
                LinConstr.push_back(Constr);
            }
        }
    }

public:

    bool CheckLinearConstr()
    {
        for (size_t i=0;i<LinConstr.size();i++)
        {
            if (std::isnan(LinConstr[i].RHSide))return false;
            if (std::isnan(LinConstr[i].Weight))return false;
            for (size_t j=0;j<LinConstr[i].LHSide.size();j++)
            {
                if (LinConstr[i].LHSide[j].IndexVar<0)return false;
                if (LinConstr[i].LHSide[j].IndexCoord<0)return false;
                if (LinConstr[i].LHSide[j].IndexCoord>2)return false;
                if (std::isnan(LinConstr[i].LHSide[j].W))return false;
            }
        }
        return true;
    }

    void Solve()
    {
        //std::cout<<"Total Lin Constr:"<<LinConstr.size()<<std::endl;
        Geo::LinearConstraintLeastSQSolver<ScalarType> LinSqSolver;
        if (!CheckLinearConstr())
        {std::cout<<"Error Nan Solve 0!!!!"<<std::endl;exit(0);}

        LinSqSolver.Init(LinConstr);
        std::vector<ScalarType> Solution;
        LinSqSolver.Solve(Solution);
        //std::cout<<"Solution:"<<Solution.size()<<std::endl;

        for (size_t i=0;i<SolvedVertPos.size();i++)
        {
            int IndexX=(i*3);
            int IndexY=IndexX+1;
            int IndexZ=IndexX+2;
            ScalarType ValX=Solution[IndexX];
            ScalarType ValY=Solution[IndexY];
            ScalarType ValZ=Solution[IndexZ];
            if (std::isnan(ValX)){std::cout<<"Error Nan Solve !!!!"<<i<<std::endl;exit(0);}
            if (std::isnan(ValY)){std::cout<<"Error Nan Solve !!!!"<<i<<std::endl;exit(0);}
            if (std::isnan(ValZ)){std::cout<<"Error Nan Solve !!!!"<<i<<std::endl;exit(0);}
            SolvedVertPos[i]=Geo::Point3<ScalarType >(ValX,ValY,ValZ);
        }
    }

    void Init(//const std::vector<Geo::Point3<ScalarType> > &BoundaryPos,
              const std::vector<Geo::Point3<ScalarType> > &ToFixPos,
              const std::vector<Geo::Point3<ScalarType> > &AnchorPos,
              const std::vector<int > &BoundIdx,
              std::vector<Geo::Point3<ScalarType> > &BoundPos)
    {
        InitHasDevelopConstr();
        LinConstr.clear();
        CornerPosSet=std::set<Geo::Point3<ScalarType> >(ToFixPos.begin(),ToFixPos.end());
        
        // std::cout<<"Check 0"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        AddProximityConstraints(BoundIdx,BoundPos);

        // std::cout<<"Check 1"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        // std::cout<<"Check 2"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        if (DevelWeight>0)
            AddDevelopConstraints();
        
    //     std::cout<<"Check 3"<<std::endl;
    //    if (!CheckLinearConstr())exit(0);

        if (ProximityWeight>0)
            AddProximityConstraints(ToFixPos,AnchorPos);
        
        // std::cout<<"Check 4"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        if (WeightSeamConstr>0)
            AddSeamConstraints();
        
        // std::cout<<"Check 5"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        for (size_t i=0;i<LinConstr.size();i++)
        {
            if (LinConstr[i].hasNaNInf())
            {std::cout<<"Error on LinConstrs 0"<<std::endl;exit(0);}
        }

        // std::cout<<"Check 6"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        if (LaplacianWeight>0)
            AddLaplacianConstraints();

        for (size_t i=0;i<LinConstr.size();i++)
        {
            if (LinConstr[i].hasNaNInf())
            {std::cout<<"Error on LinConstrs 1"<<std::endl;exit(0);}
        }

        // std::cout<<"Check 7"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        if (WeightBorderSmooth>0)
            AddBoundarySmoothConstr(ToFixPos);//BoundaryPos);
        
        // std::cout<<"Check 8"<<std::endl;
        // if (!CheckLinearConstr())exit(0);

        if (BendingSmoothWeight>0)
            AddBendingConstr();

        // std::cout<<"Check 9"<<std::endl;
        // if (!CheckLinearConstr())exit(0);
        // std::cout<<"Check 10"<<std::endl;
    }

    //    void FinalSmooth()
    //    {
    //        std::vector<int> FixedV;
    //        assert(HasDevelopConstr.size()==SolvedVertPos.size());
    //        for (int i=0;i<(int)HasDevelopConstr.size();i++)
    //        {
    //            if (!HasDevelopConstr[i])continue;
    //            FixedV.push_back(i);
    //        }
    //        std::vector<size_t> BorderV;
    //        Geo::getBorderVert(ConnectivityMesh,BorderV);
    //        FixedV.insert(FixedV.end(),BorderV.begin(),BorderV.end());

    //        //        (std::vector<Geo::Point3<ScalarType> > &VertPos,
    //        //                             const std::vector<std::vector<int> > &Faces,
    //        //                             int NumIte,
    //        //                             const std::vector<int> &FixedVert=std::vector<int>(),
    //        //                             ScalarType Damp=0.5)
    //        Geo::SmoothLaplacian<ScalarType>(SolvedVertPos,ConnectivityMesh,50,FixedV,true,0);
    //        //Geo::SmoothLaplacianImplicit<ScalarType>(SolvedVertPos,ConnectivityMesh,FixedV);
    //    }

    //    void FinalSmooth()
    //    {
    //        //compute the projecting Segs
    //        //std::vector<Geo::Segment3<ScalarType> >

    //        std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    //        Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,FaceNormals,VertNormals);
    //        std::vector<int> FixedV;
    //        assert(HasDevelopConstr.size()==SolvedVertPos.size());
    //        for (int i=0;i<(int)HasDevelopConstr.size();i++)
    //        {
    //            if (!HasDevelopConstr[i])continue;
    //            FixedV.push_back(i);
    //        }

    //        //get border seq
    //        std::vector<std::vector<int> > BorderVIdx;
    //        getBorderSequncesVert(ConnectivityMesh,BorderVIdx);
    ////        std::vector<bool> IsB;
    ////        Geo::getBorderVert(ConnectivityMesh,IsB);
    //        //project on planes
    //        for (size_t i=0;i<BorderVIdx.size();i++)
    //        {
    //            int IndexStart=-1;
    //            for (size_t j=0;j<BorderVIdx[i].size();j++)
    //            {
    //                int IndexV=BorderVIdx[i][j];
    //                if (HasDevelopConstr[IndexV])continue;
    //                IndexStart=j;
    //            }
    //            if (IndexStart==-1)
    //            {
    //                std::cout<<"WARNING PATCH WITH NO RULING LINES"<<std::endl;
    //                continue;
    //            }
    //            //else project on plane
    //            if (IndexStart!=-1)
    //                std::rotate(BorderVIdx[i].begin(), BorderVIdx[i].begin() + IndexStart, BorderVIdx[i].end());

    //            assert(HasDevelopConstr[BorderVIdx[i][0]]);
    //            int PrevConstr=BorderVIdx[i][0];
    //            for (size_t j=1;j<BorderVIdx[i].size();j++)
    //            {
    //                int CurrV=BorderVIdx[i][j];
    //                if (HasDevelopConstr[CurrV])
    //                {
    //                    PrevConstr=CurrV;
    //                    continue;
    //                }
    //                int NextConstr=-1;

    //                //find the next one
    //                for (size_t k=1;k<BorderVIdx[i].size();k++)
    //                {
    //                    int currIdx=(j+k)%BorderVIdx[i].size();
    //                    int IndexV=BorderVIdx[i][currIdx];
    //                    if (HasDevelopConstr[IndexV])
    //                    {
    //                        NextConstr=IndexV;
    //                        continue;
    //                    }
    //                }
    //                if (NextConstr==-1)
    //                {
    //                    std::cout<<"WARNING WRONG BORDER INTERPOLATION"<<std::endl;
    //                    continue;
    //                }
    //                Geo::Point3<ScalarType> CurrP=SolvedVertPos[CurrV];
    //                Geo::Point3<ScalarType> P0=SolvedVertPos[PrevConstr];
    //                Geo::Point3<ScalarType> P1=SolvedVertPos[NextConstr];
    //                Geo::Point3<ScalarType> N0=VertNormals[PrevConstr];
    //                Geo::Point3<ScalarType> N1=VertNormals[NextConstr];
    //                Geo::Point3<ScalarType> Dir=P1-P0;
    //                Dir.Normalize();
    //                N0=MakeOrthogonalTo(N0,Dir);
    //                N1=MakeOrthogonalTo(N1,Dir);

    //                //then find the plane
    //                ScalarType dist0=(P0-CurrP).Norm();
    //                ScalarType dist1=(P1-CurrP).Norm();
    //                ScalarType lambda=0.5;//1-(dist0/(dist0+dist1));
    //                Geo::Point3<ScalarType> Origin=(SolvedVertPos[PrevConstr]*lambda+
    //                                                SolvedVertPos[NextConstr]*(1-lambda));

    //                Geo::Point3<ScalarType> OriP=(P0*lambda+P1*(1-lambda));
    //                Geo::Point3<ScalarType> NormP=(N0*lambda+N1*(1-lambda));
    //                Geo::Plane3<ScalarType> ProjPl;
    //                ProjPl.Init(OriP,NormP);

    //                SolvedVertPos[CurrV]=ProjPl.Project(CurrP);
    //            }
    //        }
    //        std::vector<size_t> BorderV;
    //        Geo::getBorderVert(ConnectivityMesh,BorderV);
    //        FixedV.insert(FixedV.end(),BorderV.begin(),BorderV.end());

    //        //        (std::vector<Geo::Point3<ScalarType> > &VertPos,
    //        //                             const std::vector<std::vector<int> > &Faces,
    //        //                             int NumIte,
    //        //                             const std::vector<int> &FixedVert=std::vector<int>(),
    //        //                             ScalarType Damp=0.5)
    //        Geo::SmoothLaplacian<ScalarType>(SolvedVertPos,ConnectivityMesh,50,FixedV,true,0);
    //        //Geo::SmoothLaplacianImplicit<ScalarType>(SolvedVertPos,ConnectivityMesh,FixedV);
    //    }

    void RotatedFacePos(Geo::Point3<ScalarType> N0,
                        Geo::Point3<ScalarType> N1,
                        int IndexF,
                        std::vector<Geo::Point3<ScalarType> > &NewFaceP)
    {
        Eigen::Matrix3<ScalarType> Rot=Geo::PointMatch<ScalarType>::BestRotationMatrix(N0,N1);

        Geo::Point3<ScalarType> Bary(0,0,0);
        for (size_t i=0;i<ConnectivityMesh[IndexF].size();i++)
        {
            int VertIdx=ConnectivityMesh[IndexF][i];
            Bary+=SolvedVertPos[VertIdx];
        }
        Bary=Bary/ConnectivityMesh[IndexF].size();

        NewFaceP.clear();
        NewFaceP.resize(ConnectivityMesh[IndexF].size(),Geo::Point3<ScalarType>(0,0,0));
        for (size_t i=0;i<ConnectivityMesh[IndexF].size();i++)
        {
            int VertIdx=ConnectivityMesh[IndexF][i];
            Geo::Point3<ScalarType> VertPos=SolvedVertPos[VertIdx];
            VertPos=VertPos-Bary;
            VertPos=Rot*VertPos;
            VertPos=VertPos+Bary;
            NewFaceP[i]=VertPos;
        }
    }

    //    void FinalSmooth(int IteNum=100,ScalarType Damp=0.5)
    //    {

    //        std::set<std::pair<int,int> > DevelESet(DevelopEdges.begin(),DevelopEdges.end());

    //        std::vector<Geo::Point3<ScalarType> > OrigPos=SolvedVertPos;

    //        for (size_t curr_ite=0;curr_ite<IteNum;curr_ite++)
    //        {
    //            //std::vector<Geo::Point3<ScalarType> > NewPos=SolvedVertPos;
    //            std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    //            Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,FaceNormals,VertNormals);

    //            std::vector<std::vector<int> > NextF,NextE;
    //            Geo::getFFAdjacency(ConnectivityMesh, NextF,NextE);
    //            std::vector<Geo::Point3<ScalarType> > TargetPos(SolvedVertPos.size(),Geo::Point3<ScalarType>(0,0,0));
    //            std::vector<int > TargetNum(SolvedVertPos.size(),0);

    ////            std::vector<Geo::Point3<ScalarType> > BaryF(SolvedVertPos.size(),
    ////                                                        Geo::Point3<ScalarType>(0,0,0));

    ////            for (size_t i=0;i<ConnectivityMesh.size();i++)
    ////            {
    ////                for (size_t j=0;j<ConnectivityMesh[i].size();j++)
    ////                {
    ////                    int VertIdx=ConnectivityMesh[i][j];
    ////                    BaryF[i]+=SolvedVertPos[VertIdx];
    ////                }
    ////                BaryF[i]/=ConnectivityMesh[i].size();
    ////            }

    //            for (size_t i=0;i<ConnectivityMesh.size();i++)
    //            {
    //                Geo::Point3<ScalarType> N0=FaceNormals[i];
    //                for (size_t j=0;j<ConnectivityMesh[i].size();j++)
    //                {
    //                    int IndexV0=ConnectivityMesh[i][j];
    //                    int IndexV1=ConnectivityMesh[i][(j+1)%ConnectivityMesh[i].size()];
    //                    std::pair<int,int> Key(std::min(IndexV0,IndexV1),std::max(IndexV0,IndexV1));
    //                    if (DevelESet.count(Key)>0)continue;
    //                    if (NextF[i][j]==-1)continue;
    //                    int NextFIdx=NextF[i][j];
    //                    Geo::Point3<ScalarType> N1=FaceNormals[NextFIdx];
    //                    std::vector<Geo::Point3<ScalarType> > NewFacePos;
    //                    RotatedFacePos(N0,N1,i,NewFacePos);

    //                    for (size_t k=0;k<NewFacePos.size();k++)
    //                    {
    //                        int VertIdx=ConnectivityMesh[i][k];
    //                        TargetPos[VertIdx]+=NewFacePos[k];
    //                        TargetNum[VertIdx]++;
    //                    }
    //                }
    //            }

    //            for (size_t i=0;i<TargetPos.size();i++)
    //            {
    //                if (HasDevelopConstr[i])continue;
    //                if (TargetNum[i]==0)continue;

    //                TargetPos[i]=TargetPos[i]/TargetNum[i];
    //                SolvedVertPos[i]=SolvedVertPos[i]*Damp+TargetPos[i]*(1-Damp);
    //            }
    //        }
    ////        std::vector<bool> IsB;
    ////        Geo::getBorderVert(ConnectivityMesh,IsB);
    ////        std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    ////        Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,FaceNormals,VertNormals);
    ////        for (size_t i=0;i<OrigPos.size();i++)
    ////        {
    ////            if (IsB[i])continue;
    ////            Geo::Plane3<ScalarType> Pl;
    ////            Pl.Init(SolvedVertPos[i],VertNormals[i]);
    ////            SolvedVertPos[i]=Pl.Project(OrigPos[i]);;
    ////        }
    //    }

    //    void ReprojectOnRuling()
    //    {

    //        //reproject along best line
    //        std::vector<Geo::Line3<ScalarType> > FittedLines;
    //        DevelopableStatistics<ScalarType>::GetProjectingLine(SolvedVertPos,DevelopEdges,FittedLines);
    //        std::vector<std::pair<int,int> > FittedSegs;
    //        std::set<int> ExtremeSegs;
    //        for (size_t i=0;i<DevelopEdges.size();i++)
    //        {
    //            int IndV0=DevelopEdges[i].first;
    //            int IndV1=DevelopEdges[i].second;
    //            FittedSegs.push_back(std::pair<int,int>(std::min(IndV0,IndV1),std::max(IndV0,IndV1)));
    //            ExtremeSegs.insert(IndV0);
    //            ExtremeSegs.insert(IndV1);
    //            Geo::Point3<ScalarType> Pos0=SolvedVertPos[IndV0];
    //            Geo::Point3<ScalarType> Pos1=SolvedVertPos[IndV1];
    //            Geo::Line3<ScalarType> ProjLine=FittedLines[i];
    //            SolvedVertPos[IndV0]=ProjLine.ClosestPoint(Pos0);
    //            SolvedVertPos[IndV1]=ProjLine.ClosestPoint(Pos1);
    //        }

    //        //then smooth
    //        std::vector<bool> IsB;
    //        Geo::getBorderVert(ConnectivityMesh,IsB);
    //        std::vector<int> FixedVert;
    //        for (size_t i=0;i<SolvedVertPos.size();i++)
    //            if (IsB[i])FixedVert.push_back(i);

    //        SmoothLaplacian(SolvedVertPos,ConnectivityMesh,100,
    //                        FixedVert,DevelopEdges);

    //    }

    //    void FinalReproject(int IteNum=100,ScalarType Damp=0.5)
    //    {
    ////        std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    ////        Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,FaceNormals,VertNormals);

    //        //reproject along best line

    //        //DevelopableRemesh<ScalarType>::SmoothWithRuling(SolvedVertPos,ConnectivityMesh,DevelopEdges);
    //        DevelopableRemesh<ScalarType>::ReprojectOnRuling(SolvedVertPos,DevelopEdges);

    //        DevelopableRemesh<ScalarType>::RemeshWithRuling(SolvedVertPos,ConnectivityMesh,DevelopEdges);
    ////        DevelopableRemesh<ScalarType>::ReprojectOnRuling(SolvedVertPos,DevelopEdges);

    ////        std::vector<Geo::Line3<ScalarType> > FittedLines;
    ////        DevelopableStatistics<ScalarType>::GetProjectingLine(SolvedVertPos,DevelopEdges,FittedLines);
    ////        std::vector<std::pair<int,int> > FittedSegs;
    ////        std::set<int> ExtremeSegs;
    ////        for (size_t i=0;i<DevelopEdges.size();i++)
    ////        {
    ////            int IndV0=DevelopEdges[i].first;
    ////            int IndV1=DevelopEdges[i].second;
    ////            FittedSegs.push_back(std::pair<int,int>(std::min(IndV0,IndV1),std::max(IndV0,IndV1)));
    ////            ExtremeSegs.insert(IndV0);
    ////            ExtremeSegs.insert(IndV1);
    ////            Geo::Point3<ScalarType> Pos0=SolvedVertPos[IndV0];
    ////            Geo::Point3<ScalarType> Pos1=SolvedVertPos[IndV1];
    ////            Geo::Line3<ScalarType> ProjLine=FittedLines[i];
    ////            SolvedVertPos[IndV0]=ProjLine.ClosestPoint(Pos0);
    ////            SolvedVertPos[IndV1]=ProjLine.ClosestPoint(Pos1);
    ////        }

    ////        //get boundary sequences
    ////        std::vector<std::vector<int> > NextF,NextE;
    ////        Geo::getFFAdjacency(ConnectivityMesh,NextF,NextE);
    ////        std::vector<std::vector<int > > BorderVIdx;
    ////        getBorderSequncesVert(ConnectivityMesh,NextF,NextE,BorderVIdx);

    ////        //resort border from one extreme
    ////        for (size_t i=0;i<BorderVIdx.size();i++)
    ////        {
    ////            int starting=-1;
    ////            for (size_t j=0;j<BorderVIdx[i].size();j++)
    ////            {
    ////                int CuccVIDX=BorderVIdx[i][j];
    ////                if (ExtremeSegs.count(CuccVIDX)==0)continue;
    ////                starting=j;
    ////                break;
    ////            }
    ////            if (starting==-1)continue;
    ////            std::rotate(BorderVIdx[i].begin(), BorderVIdx[i].begin()+starting, BorderVIdx[i].end());
    ////        }

    ////        //then reproejct borders
    ////        for (size_t i=0;i<BorderVIdx.size();i++)
    ////        {
    ////            int CornIdx0=BorderVIdx[i][0];
    ////            if (ExtremeSegs.count(CornIdx0)==0)continue;
    ////            for (size_t j=0;j<BorderVIdx[i].size();j++)
    ////            {
    ////                int CuccVIDX=BorderVIdx[i][j];
    ////                if (ExtremeSegs.count(CuccVIDX)>0)
    ////                {
    ////                    CornIdx0=CuccVIDX;
    ////                    continue;
    ////                }
    ////                //find next
    ////                int sizeB=BorderVIdx[i].size();
    ////                int CornIdx1=-1;
    ////                for (size_t k=0;k<sizeB;k++)
    ////                {
    ////                    int CuccVIDX=BorderVIdx[i][(j+k+1)%sizeB];
    ////                    if (ExtremeSegs.count(CuccVIDX)>0)
    ////                    {
    ////                        CornIdx1=CuccVIDX;
    ////                        break;
    ////                    }
    ////                }
    ////                if (CornIdx1==-1)continue;
    ////                if (CornIdx0==CornIdx1)continue;

    ////                Geo::Plane3<ScalarType> Pl;
    ////                Geo::Point3<ScalarType> P0=SolvedVertPos[CornIdx0];
    ////                Geo::Point3<ScalarType> P1=SolvedVertPos[CornIdx1];
    ////                Geo::Point3<ScalarType> Center=(P0+P1)/2;
    ////                Geo::Point3<ScalarType> AvgNorm=VertNormals[CornIdx0]+VertNormals[CornIdx1];
    ////                AvgNorm.Normalize();
    ////                Pl.Init((P0+P1)/2,AvgNorm);

    ////                SolvedVertPos[CuccVIDX]=Pl.Project(SolvedVertPos[CuccVIDX]);
    ////            }
    ////        }

    //        //        //then smooth
    //        //        std::vector<bool> IsB;
    //        //        Geo::getBorderVert(ConnectivityMesh,IsB);
    //        //        std::vector<int> FixedVert;
    //        //        for (size_t i=0;i<SolvedVertPos.size();i++)
    //        //            if (IsB[i])FixedVert.push_back(i);

    //        //        SmoothLaplacian(SolvedVertPos,ConnectivityMesh,IteNum,
    //        //                        FixedVert,DevelopEdges);

    //        //       //plane reprojection
    //        //        std::vector<std::vector<int> > Kernel;
    //        //        Geo::FindVertexStar(ConnectivityMesh,Kernel);
    //        //        for (size_t curr_ite=0;curr_ite<IteNum;curr_ite++)
    //        //        {

    //        //            std::vector<Geo::Point3<ScalarType> > TargetPos=SolvedVertPos;
    //        //            //std::vector<int > TargetNum(SolvedVertPos.size(),0);

    //        //            for (size_t i=0;i<Kernel.size();i++)
    //        //            {
    //        //                std::vector<Geo::Point3<ScalarType> > KernelP;
    //        //                for (size_t j=0;j<Kernel[i].size();j++)
    //        //                {
    //        //                    int IndexV=Kernel[i][j];
    //        //                    if (IndexV==(int)i)continue;
    //        //                    KernelP.push_back(SolvedVertPos[IndexV]);
    //        //                }
    //        //                if (KernelP.size()>2)
    //        //                {
    //        //                    Geo::Plane3<ScalarType> ProjPl;
    //        //                    Geo::FittingPoint<ScalarType>::FitPlaneToPointSet(KernelP,ProjPl);
    //        //                    TargetPos[i]=ProjPl.Project(TargetPos[i]);
    //        //                }
    //        //            }

    //        //            for (size_t i=0;i<TargetPos.size();i++)
    //        //            {
    //        //                if (HasDevelopConstr[i])continue;
    //        //                SolvedVertPos[i]=SolvedVertPos[i]*Damp+TargetPos[i]*(1-Damp);
    //        //            }
    //        //        }

    //        //        std::vector<bool> IsB;
    //        //        Geo::getBorderVert(ConnectivityMesh,IsB);
    //        //        std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    //        //        Geo::ComputeNormals(SolvedVertPos,ConnectivityMesh,FaceNormals,VertNormals);
    //        //        for (size_t i=0;i<OrigPos.size();i++)
    //        //        {
    //        //            if (IsB[i])continue;
    //        //            Geo::Plane3<ScalarType> Pl;
    //        //            Pl.Init(SolvedVertPos[i],VertNormals[i]);
    //        //            SolvedVertPos[i]=Pl.Project(OrigPos[i]);;
    //        //        }
    //    }

    void FinalReproject(int SmoothNum=10,ScalarType Damp=0.5)
    {
        //first unify points
        std::map<Geo::Point3<ScalarType>,std::vector<int> > PosToPoint;
        for (size_t i=0;i<TargetVertPos.size();i++)
            PosToPoint[TargetVertPos[i]].push_back(i);

        typename std::map<Geo::Point3<ScalarType>,std::vector<int> >::iterator Ite;
        std::vector<std::vector<int> > ToAvg;
        for (Ite=PosToPoint.begin();Ite!=PosToPoint.end();Ite++)
            ToAvg.push_back((*Ite).second);

        for (size_t i=0;i<ToAvg.size();i++)
        {
            if (ToAvg[i].size()<=1)continue;
            Geo::Point3<ScalarType> AVGpos(0,0,0);
            for (size_t j=0;j<ToAvg[i].size();j++)
            {
                int IndexV=ToAvg[i][j];
                AVGpos+=SolvedVertPos[IndexV];
            }
            AVGpos/=ToAvg[i].size();
            for (size_t j=0;j<ToAvg[i].size();j++)
            {
                int IndexV=ToAvg[i][j];
                SolvedVertPos[IndexV]=AVGpos;
            }
        }

        //DevelopableRemesh<ScalarType>::SmoothWithRuling(SolvedVertPos,ConnectivityMesh,DevelopEdges);
//        std::vector<Geo::Point3<ScalarType> > UnifiedPos=SolvedVertPos;
//        std::vector<std::vector<int> > UnifiedFaces=ConnectivityMesh;
        //RemoveDuplicatedVert(

        std::vector<std::vector<int> > NextF,NextE;
        Geo::getFFAdjacency(ConnectivityMesh,NextF,NextE);
        std::map<Geo::Point3<ScalarType>,std::vector<int> > PosNeigh;
        for (size_t i=0;i<ConnectivityMesh.size();i++)
        {
            for (size_t j=0;j<ConnectivityMesh[i].size();j++)
            {
                if (NextF[i][j]!=-1)continue;
                int V0=ConnectivityMesh[i][j];
                int V1=ConnectivityMesh[i][(j+1)%ConnectivityMesh[i].size()];
                Geo::Point3<ScalarType> P0=TargetVertPos[V0];
                Geo::Point3<ScalarType> P1=TargetVertPos[V1];
                PosNeigh[P0].push_back(V1);
                PosNeigh[P1].push_back(V0);
            }
        }

        //then smooth borders
        std::vector<bool> IsB;
        std::set<Geo::Point3<ScalarType> > ConstrP;
        for (size_t i=0;i<TargetVertPos.size();i++)
        {
            if (!HasDevelopConstr[i])continue;
            ConstrP.insert(TargetVertPos[i]);
        }

        Geo::getBorderVert(ConnectivityMesh,IsB);
        // NEW: the border smoothing after the solve is off by default: it
        // moved the vertices next to the corners after the solve (V next to
        // the corners, or a spike / step if the corners were excluded); the
        // border is already smoothed inside the solve (WeightBorderSmooth)
        if (!FinalReprojectSmoothBorder)SmoothNum=0;
        for (int s=0;s<SmoothNum;s++)
        {
            std::vector<Geo::Point3<ScalarType> > NewSolvedPos=SolvedVertPos;

            for (size_t i=0;i<TargetVertPos.size();i++)
            {
                if (!IsB[i])continue;

                Geo::Point3<ScalarType> PTarg=TargetVertPos[i];
                if(ConstrP.count(PTarg)>0)continue;
                // NEW: the corners are not smoothed (their neighbours are on
                // the sides of different patches: the average pulled the
                // corner inside and the border made a kink next to it)
                if(CornerPosSet.count(PTarg)>0)continue;
                Geo::Point3<ScalarType> Avg(0,0,0);
                if (PosNeigh[PTarg].size()<2)continue;

                Geo::Point3<ScalarType> CurrP=SolvedVertPos[i];

                ScalarType minl=std::numeric_limits<ScalarType>::max();
                for (size_t j=0;j<PosNeigh[PTarg].size();j++)
                {
                  int IndexN=PosNeigh[PTarg][j];
                  Geo::Point3<ScalarType> SolvedP=SolvedVertPos[IndexN];

                  minl=std::min(minl,(SolvedP-CurrP).Norm());
                  //Avg+=SolvedP;
                }
                for (size_t j=0;j<PosNeigh[PTarg].size();j++)
                {
                  int IndexN=PosNeigh[PTarg][j];
                  Geo::Point3<ScalarType> SolvedP=SolvedVertPos[IndexN];
                  Geo::Point3<ScalarType> Dir=SolvedP-CurrP;
                  Dir.Normalize();
                  Dir=Dir*minl;
                  Avg+=Dir;
                }
                Avg/=PosNeigh[PTarg].size();
                Geo::Point3<ScalarType> TargetP=NewSolvedPos[i]+Avg;
                NewSolvedPos[i]=NewSolvedPos[i]*Damp+TargetP*(1-Damp);
            }
            SolvedVertPos=NewSolvedPos;

        }

        // // NEW: the corners (not smoothed above, the average made a V next to
        // // them) follow their border neighbours with the same displacement:
        // // kept fixed they stuck out of the moved border as a spike
        // {
        // std::vector<Geo::Point3<ScalarType> > NewSolvedPos=SolvedVertPos;
        // for (size_t i=0;i<TargetVertPos.size();i++)
        // {
        // if (!IsB[i])continue;
        // Geo::Point3<ScalarType> PTarg=TargetVertPos[i];
        // if(CornerPosSet.count(PTarg)==0)continue;
        // if (PosNeigh[PTarg].size()==0)continue;
        // Geo::Point3<ScalarType> AvgMove(0,0,0);
        // for (size_t j=0;j<PosNeigh[PTarg].size();j++)
        // {
        // int IndexN=PosNeigh[PTarg][j];
        // AvgMove+=SolvedVertPos[IndexN]-TargetVertPos[IndexN];
        // }
        // AvgMove/=PosNeigh[PTarg].size();
        // NewSolvedPos[i]=PTarg+AvgMove;
        // }
        // SolvedVertPos=NewSolvedPos;
        // }
        // (not needed without the border smoothing after the solve)

        //WriteOBJ("de.obj",SolvedVertPos,ConnectivityMesh);
        DevelopableRemesh<ScalarType>::ReprojectOnRuling(SolvedVertPos,DevelopEdges);


        //DevelopableRemesh<ScalarType>::SmoothWithRuling(SolvedVertPos,ConnectivityMesh,DevelopEdges);

        //reproject along best line
        //DevelopableRemesh<ScalarType>::ReprojectBorder(SolvedVertPos,ConnectivityMesh,DevelopEdges);
        //std::vector<Geo::Point3<ScalarType > > &TargetVertPos;
        //std::vector<Geo::Point3<ScalarType > > NewVertPos;
        //std::vector<std::vector<int> > NewConnectivity;
        //DevelopableRemesh<ScalarType>::RemeshWithRuling(SolvedVertPos,ConnectivityMesh,DevelopEdges,NewVertPos,NewConnectivity);
        //DevelopableRemesh<ScalarType>::ReprojectOnRuling(SolvedVertPos,DevelopEdges);
    }

    DevelopableApproximation(std::vector<Geo::Point3<ScalarType > > &_TargetVertPos,
                             std::vector<Geo::Point3<ScalarType > > &_SolvedVertPos,
                             std::vector<std::vector<int> > &_ConnectivityMesh,
                             std::vector<std::pair<int,int> > &_DevelopEdges,
                             std::vector<BendingConstrType> &_BendingConstr):
        TargetVertPos(_TargetVertPos),
        SolvedVertPos(_SolvedVertPos),
        ConnectivityMesh(_ConnectivityMesh),
        DevelopEdges(_DevelopEdges),
        BendingConstr(_BendingConstr)
    {
        // BilaplacianBorder=true;
        // BendingWeight=0;//4;
        // LaplacianWeight=1;///0.1;//0.001;
        // PoximityWeight=1;//0.1;//0.001;
        // WeightBorderSmooth=0;//0.001;
        // WeightSideAnchor=0;
        // DevelWeight=1000000;
        // WeightSeamConstr=100;
        // WeightFixedConstr=0;//10;
        // AdaptiveBend=true;

        //keeping shape terms
        
        LaplacianWeight=1;
        LaplacianVert=VTAll;

        ProximityWeight=1;
        ProximityVert=VTRuling;

        //developability weight
        DevelWeight=1000000;

        //fixing terms
        WeightSideAnchor=0;//0.5;
        WeightSeamConstr=100;
        WeightFixedConstr=0;//10;

        //smoothing terms
        WeightBorderSmooth=1;//2;
        BilaplacianBorder=true;
        BendingSmoothWeight=0;//4;
        AdaptiveBend=true; 
    }
};
#endif
