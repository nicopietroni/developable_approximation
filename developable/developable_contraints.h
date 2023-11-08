#ifndef ARAP_DEVELOPABLE_CONSTR_FINDER
#define ARAP_DEVELOPABLE_CONSTR_FINDER

#include "point2.h"
#include "point3.h"
#include <connectivity.h>
#include <GL/glew.h>
#include <GL_functions/GLDrawBase.h>
#include <solve/linear_constraint.h>
#include <UV_param.h>
#include "cross_field.h"

template <class ScalarType>
class UVDevelopableConstrFinder
{

public:

    enum DirectionDev{DDevU,DDevV,DDevNoDir};
    std::vector<std::pair<int,int> > MarkedEdgesU;
    std::vector<std::pair<int,int> > MarkedEdgesV;

private:

    std::vector<Geo::LinearConstraint<ScalarType> > DevConstraintsU;
    std::vector<Geo::LinearConstraint<ScalarType> > DevConstraintsV;

    void FindInterpNeigh(const std::vector<Geo::Point3<ScalarType> > &VertRestPos,
                         const std::vector<std::vector<int> > &Connectivity,
                         const std::vector<std::pair<int,int> > &MarkedEdges,
                         std::vector<std::vector<size_t> > &PerVertAdjConstr,
                         std::vector<std::vector<ScalarType> > &PerVertAdjConstrW)
    {
        std::set<std::pair<int,int> > MarkedEdgesSet(MarkedEdges.begin(),MarkedEdges.end());
        //std::cout<<"Set Made of "<<MarkedEdgesSet.size()<<std::endl;
        size_t NumV=VertRestPos.size();

        std::vector<std::vector<int> > Kernel;
        Geo::FindVertexStar(Connectivity,NumV,Kernel);
        //assert(Kernel.size()==NumV);

        PerVertAdjConstr.clear();
        PerVertAdjConstrW.clear();

        PerVertAdjConstr.resize(NumV);
        PerVertAdjConstrW.resize(NumV);

        for (int i=0;i<NumV;i++)
        {
            std::vector<int> MarkedENeigh;
            for (size_t j=0;j<Kernel[i].size();j++)
            {
                int IndexN=Kernel[i][j];
                std::pair<int,int> Entry(std::min(i,IndexN),std::max(i,IndexN));
                if (MarkedEdgesSet.count(Entry)==0)continue;
                MarkedENeigh.push_back(IndexN);
            }

            if (MarkedENeigh.size()!=2)continue;//one or multiple lines no manage
            assert(MarkedENeigh[0]!=MarkedENeigh[1]);
            int IndexV0=MarkedENeigh[0];
            int IndexV1=MarkedENeigh[1];
            PerVertAdjConstr[i].push_back(IndexV0);
            PerVertAdjConstr[i].push_back(IndexV1);
            Geo::Point3<ScalarType> CurrP=VertRestPos[i];
            Geo::Point3<ScalarType> P0=VertRestPos[IndexV0];
            Geo::Point3<ScalarType> P1=VertRestPos[IndexV1];
            ScalarType D0=(CurrP-P0).Norm();
            ScalarType D1=(CurrP-P1).Norm();
            ScalarType W1=D0/(D0+D1);
            ScalarType W0=1-W1;

            PerVertAdjConstrW[i].push_back(W0);
            PerVertAdjConstrW[i].push_back(W1);
        }
    }

    void FindMarkedEdges(const std::vector<Geo::Point2<ScalarType> > &VertRestPos,
                         const std::vector<std::vector<int> > &Connectivity,
                         const Geo::Point2<ScalarType> &TargetDir,
                         std::vector<std::pair<int,int> > &MarkedEdges)
    {
        MarkedEdges.clear();

        int NumV=(int)VertRestPos.size();
        std::vector<std::vector<int> > NextF,NextE;
        Geo::getFFAdjacency(Connectivity,NextF,NextE);

        std::vector<bool> IsB;
        Geo::getBorderVert(Connectivity,NextF,NumV,IsB);

        std::vector<std::vector<int> > Kernel;
        Geo::FindVertexStar(Connectivity,NumV,Kernel);
        assert(Kernel.size()==NumV);

        for (int i=0;i<NumV;i++)
        {
            //if (IsB[i])continue;
            int minI=-1;
            int maxI=-1;
            ScalarType minV=1;
            ScalarType maxV=-1;
            for (size_t j=0;j<Kernel[i].size();j++)
            {
                int IndexN=Kernel[i][j];
                assert(IndexN!=i);
                Geo::Point2<ScalarType> Dir=VertRestPos[i]-VertRestPos[IndexN];
                Dir.Normalize();
                ScalarType DotVal=Geo::Dot(Dir,TargetDir);
                if (DotVal<minV)
                {
                    minV=DotVal;
                    minI=j;
                }
                if (DotVal>maxV)
                {
                    maxV=DotVal;
                    maxI=j;
                }
            }

            assert(minI!=-1);
            assert(maxI!=-1);
            assert(maxI!=minI);
            int IndexV0=Kernel[i][minI];
            int IndexV1=Kernel[i][maxI];
            if (IndexV0==IndexV1)continue;

            //if border also the other should be border
            if (IsB[i] && ((!IsB[IndexV0])||(!IsB[IndexV1])))
                continue;

            if (maxV<0.9)continue;
            if (minV>-0.9)continue;

            std::pair<int,int> Entry0(std::min(IndexV0,i),std::max(IndexV0,i));
            std::pair<int,int> Entry1(std::min(IndexV1,i),std::max(IndexV1,i));
            MarkedEdges.push_back(Entry0);
            MarkedEdges.push_back(Entry1);
        }
        // sort followed by unique, to remove all duplicates
        std::sort(MarkedEdges.begin(), MarkedEdges.end());
        std::vector<std::pair<int,int> >::iterator last = std::unique(MarkedEdges.begin(), MarkedEdges.end());
        MarkedEdges.erase(last, MarkedEdges.end());
    }

    void FindEdgeDirectionByQuadConnectivity(const std::vector<Geo::Point3<ScalarType> > &VertRestPos,
                                             const std::vector<std::vector<int> > &Connectivity,
                                             std::vector<std::pair<int,int> > &DirUEdges,
                                             std::vector<std::pair<int,int> > &DirVEdges)
    {

        int NumV=(int)VertRestPos.size();
        std::vector<std::vector<int> > NextF,NextE;
        Geo::getFFAdjacency(Connectivity,NextF,NextE);

        std::vector<bool> IsB;
        Geo::getBorderVert(Connectivity,NextF,NumV,IsB);

        //sanity check
        std::vector<int>  SingularVert;
        SingularVertices(Connectivity,IsB,SingularVert);
        assert(SingularVert.size()==0);

        assert(IsAllQuad(Connectivity));


        std::vector<std::vector<DirectionDev> > DirDev(Connectivity.size(),std::vector<DirectionDev>(4,DDevNoDir));
        std::vector<bool> Has_Explored(Connectivity.size(),false);

        for (size_t i=0;i<Connectivity.size();i++)
        {
            if (Has_Explored[i])continue;

            std::vector<size_t> StackF;
            StackF.push_back(i);
            DirDev[i][0]=DDevU;
            DirDev[i][1]=DDevV;
            DirDev[i][2]=DDevU;
            DirDev[i][3]=DDevV;

            do
            {
                int CurrF=StackF.back();
                Has_Explored[CurrF]=true;

                StackF.pop_back();

                int sizeF=NextF[CurrF].size();
                assert(sizeF==4);

                for (size_t e=0;e<sizeF;e++)
                {
                    assert(DirDev[CurrF][e]!=DDevNoDir);
                    //get next face
                    int AdjF=NextF[CurrF][e];
                    assert(AdjF!=CurrF);

                    //get edge as seen from the other face
                    int AdjE=NextE[CurrF][e];

                    if (AdjF==-1)continue;
                    assert(AdjE!=-1);

                    bool has_to_diffuse=(!Has_Explored[AdjF]);
                    if (has_to_diffuse)
                    {
                        DirectionDev CurrDir=DirDev[CurrF][e];
                        assert(CurrDir!=DDevNoDir);
                        DirectionDev OtherDir=(CurrDir==DDevU)? DDevV : DDevU;

                        size_t EIdx0=AdjE;
                        size_t EIdx1=(AdjE+1)%sizeF;
                        size_t EIdx2=(AdjE+2)%sizeF;
                        size_t EIdx3=(AdjE+3)%sizeF;

                        assert((DirDev[AdjF][EIdx0]==DDevNoDir)||
                               (DirDev[AdjF][EIdx0]==CurrDir));
                        DirDev[AdjF][EIdx0]=CurrDir;

                        assert((DirDev[AdjF][EIdx1]==DDevNoDir)||
                               (DirDev[AdjF][EIdx1]==OtherDir));
                        DirDev[AdjF][EIdx1]=OtherDir;

                        assert((DirDev[AdjF][EIdx2]==DDevNoDir)||
                               (DirDev[AdjF][EIdx2]==CurrDir));
                        DirDev[AdjF][EIdx2]=CurrDir;

                        assert((DirDev[AdjF][EIdx3]==DDevNoDir)||
                               (DirDev[AdjF][EIdx3]==OtherDir));
                        DirDev[AdjF][EIdx3]=OtherDir;

                        StackF.push_back(AdjF);
                    }
                }
            }while (StackF.size()>0);
        }

        std::set<std::pair<int,int> > DirUEdgesSet;
        std::set<std::pair<int,int> > DirVEdgesSet;

        assert(DirDev.size()==Connectivity.size());
        for (size_t i=0;i<DirDev.size();i++)
        {
            assert(DirDev[i].size()==Connectivity[i].size());
            int sizeF=Connectivity[i].size();
            assert(sizeF==4);
            for (size_t j=0;j<DirDev[i].size();j++)
            {
                assert(DirDev[i][j]!=DDevNoDir);

                int IndexV0=Connectivity[i][j];
                int IndexV1=Connectivity[i][(j+1)%sizeF];

                std::pair<int,int> key(std::min(IndexV0,IndexV1),
                                       std::max(IndexV0,IndexV1));

                if (DirDev[i][j]==DDevU)
                {
                    assert(DirVEdgesSet.count(key)==0);
                    DirUEdgesSet.insert(key);
                }
                if (DirDev[i][j]==DDevV)
                {
                    assert(DirUEdgesSet.count(key)==0);
                    DirVEdgesSet.insert(key);
                }
            }
        }

        DirUEdges.clear();
        DirVEdges.clear();
        DirUEdges=std::vector<std::pair<int,int> >(DirUEdgesSet.begin(),DirUEdgesSet.end());
        DirVEdges=std::vector<std::pair<int,int> >(DirVEdgesSet.begin(),DirVEdgesSet.end());


        std::cout<<"Dir U edges "<<DirUEdges.size()<<std::endl;
        std::cout<<"Dir V edges "<<DirVEdges.size()<<std::endl;

    }

    void FindConstraints(const std::vector<Geo::Point3<ScalarType> > &VertRestPos,
                         const std::vector<std::vector<int> > &Connectivity,
                         const std::vector<std::pair<int,int> > &MarkedEdges,
                         std::vector<Geo::LinearConstraint<ScalarType> > &DevConstraints)
    {
        std::vector<std::vector<size_t> > PerVertAdjConstr;
        std::vector<std::vector<ScalarType> > PerVertAdjConstrW;

        FindInterpNeigh(VertRestPos,Connectivity,MarkedEdges,PerVertAdjConstr,PerVertAdjConstrW);

        DevConstraints.clear();

        //std::cout<<"Found:"<<PerVertAdjConstr.size()<<" constraints 0"<<std::endl;
        for (size_t i=0;i<PerVertAdjConstr.size();i++)
        {
            if (PerVertAdjConstr[i].size()==0)continue;
            //std::cout<<"Test"<<std::endl;
            //for each component
            for (size_t k=0;k<3;k++)
            {

                Geo::LinearConstraint<ScalarType> Constr;
                Constr.RHSide=0;

                //put the vertex itself
                size_t IndexVar=i;
                size_t Comp=k;
                ScalarType Weight=-1;
                Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexVar,Comp,Weight));
                //put the neighbours
                for (size_t j=0;j<PerVertAdjConstr[i].size();j++)
                {
                    size_t IndexNeigh=PerVertAdjConstr[i][j];
                    size_t CompNeigh=k;
                    ScalarType WeightNeigh=PerVertAdjConstrW[i][j];
                    Constr.LHSide.push_back(Geo::VarTerm<ScalarType>(IndexNeigh,CompNeigh,WeightNeigh));
                }
                Constr.Weight=DevelWeight;
                DevConstraints.push_back(Constr);
            }
        }
    }

    void GLDrawConstraints(const std::vector<Geo::Point3<ScalarType> > &VertPos,
                           const std::vector<std::pair<int,int> > &MarkedEdges)
    {
        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glDisable(GL_LIGHTING);
        glLineWidth(4);
        glDepthRange(0,0.9999);
        glColor3f(1.f,1.f,0);
        glBegin(GL_LINES);

        for (size_t i=0;i<MarkedEdges.size();i++)
        {
            int IndexV0=MarkedEdges[i].first;
            int IndexV1=MarkedEdges[i].second;

            Geo::Point3<ScalarType> P0=VertPos[IndexV0];
            Geo::Point3<ScalarType> P1=VertPos[IndexV1];

            GLDraw::glVertex(P0);
            GLDraw::glVertex(P1);
        }
        glEnd();
        glPopAttrib();
    }

public:

    ScalarType DevelWeight;

    void InitFromUV(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                    const std::vector<Geo::Point2<ScalarType> > &VertUVPos,
                    const std::vector<std::vector<int> > &Connectivity)
    {
        Geo::Point2<ScalarType> DirU(1,0);
        FindMarkedEdges(VertUVPos,Connectivity,DirU,MarkedEdgesU);
        Geo::Point2<ScalarType> DirV(0,1);
        FindMarkedEdges(VertUVPos,Connectivity,DirV,MarkedEdgesV);
        FindConstraints(VertPos3D,Connectivity,MarkedEdgesU,DevConstraintsU);
        FindConstraints(VertPos3D,Connectivity,MarkedEdgesV,DevConstraintsV);
    }

    void InitFrom3DTriMesh(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                           const std::vector<std::vector<int> > &TriFaces)
    {

        std::vector<size_t> FixedV;
        std::vector<Geo::Point2<ScalarType> > FixedUV;

        std::vector<Geo::Point2<ScalarType> > VertUVPos;
        Geo::UVParam<ScalarType>::Arap(VertPos3D,TriFaces,FixedV,FixedUV,VertUVPos);
        InitFromUV(VertPos3D,VertUVPos,TriFaces);
    }

    void InitFromQuadConnectivity(const std::vector<Geo::Point3<ScalarType> > &VertPos3D,
                                  const std::vector<std::vector<int> > &QuadFaces)
    {
        FindEdgeDirectionByQuadConnectivity(VertPos3D,QuadFaces,MarkedEdgesU,MarkedEdgesV);
        FindConstraints(VertPos3D,QuadFaces,MarkedEdgesU,DevConstraintsU);
        FindConstraints(VertPos3D,QuadFaces,MarkedEdgesV,DevConstraintsV);
    }

    void GetConstraints(DirectionDev DD,std::vector<Geo::LinearConstraint<ScalarType> > &DevConstraints)const
    {
        if (DD==DDevU)
            DevConstraints=DevConstraintsU;
        if (DD==DDevV)
            DevConstraints=DevConstraintsV;
    }

    void GLDrawConstraints(const std::vector<Geo::Point3<ScalarType> > &VertPos,DirectionDev DD)
    {
        if (DD==DDevU)
        {
            //std::cout<<"Drawing U"<<std::endl;
            GLDrawConstraints(VertPos,MarkedEdgesU);
        }
        if (DD==DDevV)
        {
            //std::cout<<"Drawing V"<<std::endl;
            GLDrawConstraints(VertPos,MarkedEdgesV);
        }
    }

    UVDevelopableConstrFinder()
    {
        DevelWeight=1000;
    }
};
#endif
