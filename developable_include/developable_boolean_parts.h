#ifndef DEVELOPABLE_BOOLEAN_PARTS
#define DEVELOPABLE_BOOLEAN_PARTS
#include <pos3.h>
#include <mesh_functions.h>
#include <box3.h>

template <class ScalarType>
class DevelopableBooleanParts
{

public:
enum ExtrType{ExtrudeInside,ExtrudeOutside,ExtrudeBothSides};

static void MakeSolid(std::vector<Geo::Point3<ScalarType> > &Vert,
                     std::vector<std::vector<int> > &Faces,
                     const ScalarType &Thick,
                     const ExtrType &EType=ExtrudeInside)
{
    std::vector<Geo::Point3<ScalarType> > UpperSideVert,LowerSideVert;
    std::vector<std::vector<int> > UpperSideFaces,LowerSideFaces;
    UpperSideVert=Vert;
    LowerSideVert=Vert;
    UpperSideFaces=Faces;
    LowerSideFaces=Faces;

    std::vector<Geo::Point3<ScalarType> > FaceNormals,VertNormals;
    Geo::ComputeNormals(Vert,Faces,FaceNormals,VertNormals);
    for (size_t i=0;i<Vert.size();i++)
    {
        switch (EType)
        {
        case ExtrudeInside:
            LowerSideVert[i]-=(VertNormals[i]*Thick);
            break;
        case ExtrudeOutside:
            UpperSideVert[i]+=(VertNormals[i]*Thick);
            break;
        default:
            LowerSideVert[i]-=(VertNormals[i]*Thick/2);
            UpperSideVert[i]+=(VertNormals[i]*Thick/2);
            break;
        }
    }
    
    // std::vector<Geo::Point3<ScalarType> > BothSidesVert=LowerSideVert;
    // std::vector<std::vector<int> > BothSidesFaces=LowerSideFaces;
    // AppendMesh(BothSidesVert,BothSidesFaces,UpperSideVert,UpperSideFaces);

    //then connect borders
    std::vector<std::vector<int> > FacesSide;
    std::vector<std::vector<int> > BorderVIdx;
    getBorderSequncesVert(Faces,BorderVIdx);
    for (size_t i=0;i<BorderVIdx.size();i++)
    {
        size_t SizeSeq=BorderVIdx[i].size();
        for (size_t j=0;j<SizeSeq;j++)
        {
            int VIdx0=BorderVIdx[i][j];
            int VIdx1=BorderVIdx[i][(j+1)%SizeSeq];

            FacesSide.resize(FacesSide.size()+1);
            FacesSide.back().push_back(VIdx1);
            FacesSide.back().push_back(VIdx0+LowerSideVert.size());
            FacesSide.back().push_back(VIdx0);

            FacesSide.resize(FacesSide.size()+1);
            FacesSide.back().push_back(VIdx0+LowerSideVert.size());
            FacesSide.back().push_back(VIdx1);
            FacesSide.back().push_back(VIdx1+LowerSideVert.size());
        }
    }
    //invert lower orientation
    InvertOrientation(LowerSideFaces);
   
    //then attach the meshes
    Vert=UpperSideVert;
    Faces=UpperSideFaces;
    AppendMesh(Vert,Faces,LowerSideVert,LowerSideFaces);
    Faces.insert(Faces.end(), FacesSide.begin(), FacesSide.end());

}

static void ExtractShell(const std::vector<Geo::Point3<ScalarType> > &VertDense,
                         const std::vector<std::vector<int> > &FacesDense,
                         const std::vector<Geo::Point3<ScalarType> > &VertDevel,
                         const std::vector<std::vector<int> > &FacesDevel,
                         std::vector<Geo::Point3<ScalarType> > &VertShell,
                         std::vector<std::vector<int> > &FacesShell,
                         std::vector<Geo::Point3<ScalarType> > &VertRemove,
                         std::vector<std::vector<int> > &FacesRemove,
                         int smooth_step=4)
{
    std::vector<Geo::Point3<ScalarType> > VertMerge=VertDense;
    std::vector<std::vector<int> > FaceMerge=FacesDense;
    RemoveDuplicatedVert(VertMerge,FaceMerge);

    Geo::Box3<ScalarType> BBMesh;
    BBMesh.Init(VertMerge);
    MakeSolid(VertMerge,FaceMerge,BBMesh.Diag()*0.005);
    VertShell=VertMerge;
    FacesShell=FaceMerge;

    //then smooth the one to be subtracted and inflate it
    VertRemove=VertDense;
    FacesRemove=FacesDense;
    std::vector<std::pair<int,int> > Features;
    std::vector<int > Fixed;
    Geo::SmoothLaplacian(VertRemove,FacesRemove,smooth_step,Fixed,Features,false);
    Geo::SmoothLaplacian(VertRemove,FacesRemove,smooth_step,Fixed,Features,true);
    MakeSolid(VertRemove,FacesRemove,BBMesh.Diag()*0.02,ExtrudeBothSides);
}
    
};
#endif
